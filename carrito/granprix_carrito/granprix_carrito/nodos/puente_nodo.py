"""Nodo puente: el único con red. MQTT ↔ ROS 2, enlace con el broker y tablero web.

MQTT → /granprix/entrada (JSON {topico, msg})      /granprix/salida → MQTT
/granprix/enlace (Bool, 5 Hz): hay broker. El piloto se detiene si deja de ser cierto 1,5 s.
Tablero: http://IP:8080  (GET /api/estado, POST /api/orden, GET /video.mjpg)
mensajes.csv: todo lo publicado y recibido por MQTT, con hora, tópico y contenido.
"""

from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, String

from granprix_carrito.nucleo import contrato
from granprix_carrito.nucleo.evidencia import Evidencia

from .comun import QOS_CONFIABLE, QOS_SENSOR, ahora, carpeta_tanda, json_msg, leer_json, parametros

ACCIONES = {"iniciar", "estop", "reset", "reiniciar_vuelta", "declarar"}


def crear_cliente_mqtt(identificador: str) -> Any:
    import paho.mqtt.client as mqtt

    try:  # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=identificador)
    except AttributeError:  # paho-mqtt 1.x
        return mqtt.Client(client_id=identificador)


def ruta_web() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("granprix_carrito")) / "web" / "tablero.html"
    except Exception:  # noqa: BLE001
        return Path(__file__).resolve().parents[1] / "web" / "tablero.html"


class NodoPuente(Node):
    def __init__(self) -> None:
        super().__init__("puente_mqtt")
        p = parametros(self, {
            "equipo": 1, "broker": os.environ.get("GRANPRIX_BROKER", "192.168.50.10"),
            "puerto": 1883, "usuario": "", "keepalive": 1, "puerto_web": 8080,
            "registrar_telemetria": True,
        })
        self.p = p
        self.equipo = int(p["equipo"])
        self.carpeta = carpeta_tanda(self)
        self.evidencia = Evidencia(self.carpeta, ["mensajes"])

        self.pub_entrada = self.create_publisher(String, "/granprix/entrada", QOS_CONFIABLE)
        self.pub_enlace = self.create_publisher(Bool, "/granprix/enlace", 10)
        self.pub_orden = self.create_publisher(String, "/granprix/orden", QOS_CONFIABLE)
        self.create_subscription(String, "/granprix/salida", self._salida, QOS_CONFIABLE)
        self.create_subscription(String, "/granprix/estado_carrito", self._estado, 10)
        self.create_subscription(CompressedImage, "/camara/jpeg", self._jpeg, QOS_SENSOR)

        self.estado: dict[str, Any] = {}
        self.jpeg: bytes | None = None
        self.jpeg_evento = threading.Condition()
        self.latencia_ms: float | None = None
        self._enviados: dict[int, float] = {}
        self._conectado = threading.Event()
        self._lock = threading.Lock()

        self.cliente = crear_cliente_mqtt(f"carrito{self.equipo:02d}")
        usuario = p["usuario"] or f"carrito{self.equipo:02d}"
        self.cliente.username_pw_set(usuario, os.environ.get("GRANPRIX_MQTT_CLAVE"))
        self.cliente.on_connect = self._al_conectar
        self.cliente.on_disconnect = self._al_desconectar
        self.cliente.on_message = self._al_mensaje
        self.cliente.on_publish = self._al_publicar
        self.cliente.reconnect_delay_set(1, 3)
        self.cliente.connect_async(p["broker"], int(p["puerto"]), keepalive=int(p["keepalive"]))
        self.cliente.loop_start()
        self.create_timer(0.2, self._latido)

        self.web = ThreadingHTTPServer(("0.0.0.0", int(p["puerto_web"])), self._manejador())
        self.web.daemon_threads = True
        threading.Thread(target=self.web.serve_forever, daemon=True).start()
        self.get_logger().info(f"broker {p['broker']}:{p['puerto']} como {usuario}; "
                               f"tablero en http://<IP>:{p['puerto_web']}")

    # ------------------------------------------------------------------ MQTT

    def _al_conectar(self, c: Any, _u: Any, _f: Any, rc: int) -> None:
        if rc != 0:
            self.get_logger().error(f"el broker rechazó la conexión (rc={rc})")
            return
        for s in contrato.suscripciones(self.equipo):
            c.subscribe(s, qos=1)
        self._conectado.set()
        self.get_logger().info("conectado al broker")

    def _al_desconectar(self, _c: Any, _u: Any, rc: int) -> None:
        self._conectado.clear()
        self.get_logger().warn(f"sin broker (rc={rc})")

    def _al_mensaje(self, _c: Any, _u: Any, m: Any) -> None:
        try:
            msg = json.loads(m.payload.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            msg = {"crudo": m.payload.decode("utf-8", errors="replace")}
        if not isinstance(msg, dict):
            msg = {"valor": msg}
        self.pub_entrada.publish(json_msg({"topico": m.topic, "msg": msg}))
        self.evidencia.escribir("mensajes", {"t": ahora(), "direccion": "recibido",
                                             "topico": m.topic, "contenido": msg})

    def _al_publicar(self, _c: Any, _u: Any, mid: int) -> None:
        with self._lock:
            t0 = self._enviados.pop(mid, None)
        if t0 is not None:
            self.latencia_ms = (time.monotonic() - t0) * 1000

    def _salida(self, m: String) -> None:
        d = leer_json(m)
        if not d:
            return
        topico, msg = str(d["topico"]), d["msg"]
        qos = int(d.get("qos", 1))
        info = self.cliente.publish(topico, json.dumps(msg), qos=qos,
                                    retain=bool(d.get("retain", False)))
        if qos > 0:
            with self._lock:
                self._enviados[info.mid] = time.monotonic()
                if len(self._enviados) > 200:
                    self._enviados.clear()
        if self.p["registrar_telemetria"] or not topico.endswith("/telemetria"):
            self.evidencia.escribir("mensajes", {"t": ahora(), "direccion": "publicado",
                                                 "topico": topico, "contenido": msg})

    def _latido(self) -> None:
        ok = self._conectado.is_set() and self.cliente.is_connected()
        self.pub_enlace.publish(Bool(data=ok))

    # --------------------------------------------------------------- tablero

    def _estado(self, m: String) -> None:
        d = leer_json(m)
        if d:
            self.estado = d

    def _jpeg(self, m: CompressedImage) -> None:
        with self.jpeg_evento:
            self.jpeg = bytes(m.data)
            self.jpeg_evento.notify_all()

    def estado_web(self) -> dict[str, Any]:
        return {
            **self.estado,
            "enlace": self._conectado.is_set(),
            "latencia_ms": self.latencia_ms,
            "broker": self.p["broker"],
            "hora": ahora(),
        }

    def _manejador(self) -> type[BaseHTTPRequestHandler]:
        nodo = self
        html = ruta_web()

        class Manejador(BaseHTTPRequestHandler):
            def log_message(self, *_a: Any) -> None:
                pass

            def _json(self, codigo: int, datos: Any) -> None:
                cuerpo = json.dumps(datos, ensure_ascii=False, default=float).encode()
                self.send_response(codigo)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(cuerpo)))
                self.end_headers()
                self.wfile.write(cuerpo)

            def do_GET(self) -> None:  # noqa: N802
                if self.path in ("/", "/index.html"):
                    cuerpo = html.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(cuerpo)))
                    self.end_headers()
                    self.wfile.write(cuerpo)
                elif self.path.startswith("/api/estado"):
                    self._json(200, nodo.estado_web())
                elif self.path.startswith("/video.mjpg"):
                    self._mjpeg()
                else:
                    self._json(404, {"error": "no existe"})

            def _mjpeg(self) -> None:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while rclpy.ok():
                        with nodo.jpeg_evento:
                            nodo.jpeg_evento.wait(timeout=2.0)
                            cuadro = nodo.jpeg
                        if cuadro is None:
                            continue
                        self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\n"
                                         + f"Content-Length: {len(cuadro)}\r\n\r\n".encode()
                                         + cuadro + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self) -> None:  # noqa: N802
                if not self.path.startswith("/api/orden"):
                    self._json(404, {"error": "no existe"})
                    return
                largo = int(self.headers.get("Content-Length") or 0)
                try:
                    orden = json.loads(self.rfile.read(largo) or b"{}")
                except ValueError:
                    self._json(400, {"error": "JSON inválido"})
                    return
                if not isinstance(orden, dict) or orden.get("accion") not in ACCIONES:
                    self._json(400, {"error": f"accion debe ser una de {sorted(ACCIONES)}"})
                    return
                orden["origen"] = self.client_address[0]
                nodo.pub_orden.publish(json_msg(orden))
                self._json(200, {"ok": True})

        return Manejador

    def detener(self) -> None:
        self.web.shutdown()
        self.cliente.loop_stop()
        self.cliente.disconnect()
        self.evidencia.cerrar()


def main() -> None:
    rclpy.init()
    nodo = NodoPuente()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
