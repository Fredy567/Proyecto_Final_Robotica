"""Nodo cámara: lee la cámara, mide la pose con el tag del dock, graba el video por vuelta y
manda cuadros JPEG al tablero.

Sale: /tag/medicion (JSON: t, id, dx, dy, dth, distancia, error), /camara/jpeg
      (CompressedImage, ~5 Hz) y videos/lapNN.mp4 con vuelta y tiempo superpuestos.
Entra: /granprix/estado_carrito (para saber la vuelta y si la carrera corre).

La cámara se lee con OpenCV (`dispositivo`: índice, /dev/videoN o pipeline de GStreamer). Si la
imagen de Yahboom ya publica la cámara en un tópico, poner `topico_imagen` y se usa ese.
"""

from __future__ import annotations

import glob
import math
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from granprix_carrito.nucleo.vision_tag import (
    DetectorTags,
    MontajeDock,
    ParamsCamara,
    VisionDock,
)

from .comun import QOS_SENSOR, ahora, carpeta_tanda, json_msg, leer_json, parametros


class GrabadorVideo:
    """Un MP4 por vuelta: videos/lapNN.mp4, 640 × 480 a 15 fps como mínimo."""

    def __init__(self, carpeta: Path, fps: float, tamano: tuple[int, int]):
        self.carpeta = carpeta / "videos"
        self.carpeta.mkdir(parents=True, exist_ok=True)
        self.fps, self.tamano = fps, tamano
        self.vuelta: int | None = None
        self.w: Any = None

    def escribir(self, cuadro: np.ndarray, vuelta: int) -> None:
        if vuelta != self.vuelta:
            self.cerrar()
            self.vuelta = vuelta
            ruta = self.carpeta / f"lap{vuelta:02d}.mp4"
            self.w = cv2.VideoWriter(str(ruta), cv2.VideoWriter_fourcc(*"mp4v"), self.fps,
                                     self.tamano)
        if cuadro.shape[1::-1] != self.tamano:
            cuadro = cv2.resize(cuadro, self.tamano)
        self.w.write(cuadro)

    def cerrar(self) -> None:
        if self.w is not None:
            self.w.release()
            self.w = None
        self.vuelta = None


class NodoCamara(Node):
    def __init__(self) -> None:
        super().__init__("camara_apriltag")
        p = parametros(self, {
            "dispositivo": "auto", "topico_imagen": "", "ancho": 848, "alto": 480,
            "ancho_captura": 1280, "alto_captura": 720, "fps": 15.0,
            "fov_h": 70.0, "fx": 0.0, "fy": 0.0, "cx": 0.0, "cy": 0.0,
            "distorsion": [0.0, 0.0, 0.0, 0.0, 0.0],
            "tamano_tag": 0.06, "cam_x": 0.12, "cam_y": 0.0, "inclinacion_deg": 0.0,
            "yaw_camara_deg": 0.0,
            "tag_x": 0.40, "tag_y": 0.0, "familia": "tag36h11", "decimacion": 1.0,
            "grabar_video": True, "jpeg_hz": 5.0, "jpeg_calidad": 60,
        })
        self.p = p
        if p["fx"] > 0:
            camara = ParamsCamara(p["fx"], p["fy"] or p["fx"], p["cx"] or p["ancho"] / 2,
                                  p["cy"] or p["alto"] / 2, tuple(p["distorsion"]))
        else:
            camara = ParamsCamara.desde_fov(p["ancho"], p["alto"], p["fov_h"])
        montaje = MontajeDock(
            tamano_tag=p["tamano_tag"], cam_x=p["cam_x"], cam_y=p["cam_y"],
            inclinacion_deg=p["inclinacion_deg"], tag_x=p["tag_x"], tag_y=p["tag_y"],
            yaw_deg=p["yaw_camara_deg"],
        )
        detector = DetectorTags(p["familia"], decimacion=p["decimacion"])
        self.vision = VisionDock(camara, montaje, detector)
        self.get_logger().info(f"detector {detector.motor}, cámara {camara}")
        self.carpeta = carpeta_tanda(self)
        self.video = GrabadorVideo(self.carpeta, max(15.0, p["fps"]), (p["ancho"], p["alto"]))

        self.pub_tag = self.create_publisher(String, "/tag/medicion", QOS_SENSOR)
        self.pub_jpeg = self.create_publisher(CompressedImage, "/camara/jpeg", QOS_SENSOR)
        self.create_subscription(String, "/granprix/estado_carrito", self._estado, 10)
        self.estado: dict[str, Any] = {}
        self._t_jpeg = 0.0
        self._fps_medido = 0.0
        self._parar = threading.Event()
        self._origen: int | str | None = None

        if p["topico_imagen"]:
            self.create_subscription(Image, p["topico_imagen"], self._imagen_ros, QOS_SENSOR)
            self.hilo = None
        else:
            self.hilo = threading.Thread(target=self._bucle_captura, daemon=True)
            self.hilo.start()

    def _estado(self, m: String) -> None:
        d = leer_json(m)
        if d:
            self.estado = d

    # -------------------------------------------------------------- captura

    def _abrir_en(self, origen: int | str) -> cv2.VideoCapture | None:
        """Abre la cámara y devuelve el objeto solo si entrega un cuadro de verdad.

        Se piden solo formato, ancho y alto, igual que en la prueba que funcionó estable: pedir
        además fps o tamaño de buffer hacía que esta cámara (Sonix 0c45:6368) se reiniciara.
        """
        cap = cv2.VideoCapture(origen, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.p["ancho_captura"] or self.p["ancho"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.p["alto_captura"] or self.p["alto"])
        if cap.isOpened() and cap.read()[0]:
            return cap
        cap.release()
        return None

    def _candidatos(self) -> list[int | str]:
        """Primero la ruta estable de Linux (/dev/v4l/by-id/…-video-index0), que no cambia
        aunque la cámara se reconecte con otro número y nunca apunta al nodo de metadatos;
        después lo configurado; con "auto", los /dev/video0…9 que existan."""
        disp = str(self.p["dispositivo"])
        salida: list[int | str] = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
        if disp != "auto":
            salida.append(int(disp) if disp.isdigit() else disp)
        else:
            salida += [int(d[len("/dev/video"):]) for d in sorted(glob.glob("/dev/video[0-9]"))]
        return salida

    def _abrir(self) -> cv2.VideoCapture | None:
        for origen in self._candidatos():
            cap = self._abrir_en(origen)
            if cap is not None:
                if origen != self._origen:
                    self.get_logger().info(f"cámara abierta en {origen}")
                    self._origen = origen
                return cap
        return None

    def _bucle_captura(self) -> None:
        cap = self._abrir()
        fallos = 0
        t_aviso = ahora()
        cuadros = 0
        while not self._parar.is_set():
            if cap is None:
                self.get_logger().error("ninguna cámara entrega imagen; reintento en 3 s")
                time.sleep(3.0)
                cap = self._abrir()
                continue
            ok, cuadro = cap.read()
            t = ahora()
            if not ok:
                fallos += 1
                if fallos >= 20:  # ~1 s sin imagen: la cámara se cayó o cambió de número
                    self.get_logger().error("la cámara dejó de entregar imagen; espero 2 s y "
                                            "la vuelvo a abrir")
                    cap.release()
                    time.sleep(2.0)  # que el USB termine de reconectarse antes de abrir
                    cap = self._abrir()
                    fallos = 0
                else:
                    time.sleep(0.05)
                continue
            fallos = 0
            cuadros += 1
            if t - t_aviso >= 30.0:
                self.get_logger().info(f"cámara: {cuadros / (t - t_aviso):.1f} cuadros/s")
                t_aviso, cuadros = t, 0
            try:
                self._procesar(cuadro, t)
            except Exception as e:  # noqa: BLE001 - un cuadro raro no debe matar la cámara
                self.get_logger().error(f"error procesando un cuadro: {e}")
        if cap is not None:
            cap.release()

    def _imagen_ros(self, m: Image) -> None:
        datos = np.frombuffer(bytes(m.data), np.uint8)
        if m.encoding in ("bgr8", "rgb8"):
            cuadro = datos.reshape(m.height, m.step // 3, 3)[:, : m.width]
            if m.encoding == "rgb8":
                cuadro = cv2.cvtColor(cuadro, cv2.COLOR_RGB2BGR)
        elif m.encoding == "mono8":
            cuadro = datos.reshape(m.height, m.step)[:, : m.width]
        elif m.encoding in ("yuv422_yuy2", "yuyv", "yuv422"):
            cuadro = cv2.cvtColor(datos.reshape(m.height, m.width, 2), cv2.COLOR_YUV2BGR_YUYV)
        else:
            self.get_logger().warn(f"codificación {m.encoding} no soportada", once=True)
            return
        self._procesar(cuadro, ahora())

    # -------------------------------------------------------------- proceso

    def _procesar(self, cuadro: np.ndarray, t: float) -> None:
        tamano = (int(self.p["ancho"]), int(self.p["alto"]))
        if cuadro.shape[1::-1] != tamano:
            cuadro = cv2.resize(cuadro, tamano, interpolation=cv2.INTER_AREA)
        medidas = self.vision.medir(cuadro, {1, 2, 3, 4})
        mont = self.vision.montaje
        for m in medidas:
            # Tag en el marco del carrito y rumbo desde la cámara: no dependen del giro del tag,
            # que es la parte ruidosa de la medida.
            th = math.radians(m.pose.dth)
            rx, ry = mont.tag_x - m.pose.dx, mont.tag_y - m.pose.dy
            f = math.cos(th) * rx + math.sin(th) * ry
            l_ = -math.sin(th) * rx + math.cos(th) * ry
            yaw = math.radians(mont.yaw_deg)
            fc, lc = f - mont.cam_x, l_ - mont.cam_y
            rumbo_cam = math.degrees(math.atan2(-math.sin(yaw) * fc + math.cos(yaw) * lc,
                                                math.cos(yaw) * fc + math.sin(yaw) * lc))
            self.pub_tag.publish(json_msg({
                "t": t, "id": m.id, "dx": m.pose.dx, "dy": m.pose.dy, "dth": m.pose.dth,
                "f": f, "l": l_, "rumbo_cam": rumbo_cam,
                "distancia": m.distancia, "error": m.error_reproyeccion,
            }))
        anotado = self._anotar(cuadro, medidas)
        e = self.estado
        if self.p["grabar_video"] and e.get("corriendo") and e.get("vuelta", 0) > 0:
            self.video.escribir(anotado, int(e["vuelta"]))
        elif self.video.vuelta is not None and not e.get("corriendo"):
            self.video.cerrar()
        if t - self._t_jpeg >= 1.0 / self.p["jpeg_hz"]:
            self._t_jpeg = t
            ok, buf = cv2.imencode(".jpg", anotado,
                                   [cv2.IMWRITE_JPEG_QUALITY, int(self.p["jpeg_calidad"])])
            if ok:
                msg = CompressedImage()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.format = "jpeg"
                msg.data = buf.tobytes()
                self.pub_jpeg.publish(msg)

    def _anotar(self, cuadro: np.ndarray, medidas: list[Any]) -> np.ndarray:
        img = cuadro.copy()
        for m in medidas:
            texto = f"E{m.id} dx {m.pose.dx * 100:+.1f} dy {m.pose.dy * 100:+.1f} cm " \
                    f"dth {m.pose.dth:+.1f}"
            cv2.putText(img, texto, (10, img.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 255), 2, cv2.LINE_AA)
        e = self.estado
        cron = float(e.get("cronometro") or 0.0)
        cabecera = (f"EQ{e.get('equipo', 0):02d}  Vuelta {e.get('vuelta', 0)}/"
                    f"{e.get('vueltas_total', 4)}  {int(cron // 60):02d}:{cron % 60:04.1f}  "
                    f"{e.get('estado', '')}")
        cv2.rectangle(img, (0, 0), (img.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(img, cabecera, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2,
                    cv2.LINE_AA)
        return img

    def detener(self) -> None:
        self._parar.set()
        if self.hilo is not None:
            self.hilo.join(timeout=2.0)
        self.video.cerrar()


def main() -> None:
    rclpy.init()
    nodo = NodoCamara()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
