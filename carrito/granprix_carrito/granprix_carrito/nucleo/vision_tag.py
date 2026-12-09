"""Visión del tag de dock: detecta el AprilTag 36h11 y calcula la pose del carrito en el dock.

Detección con `pupil_apriltags` si está instalado; si no, con `cv2.aruco` (OpenCV ≥ 4.7 trae
los diccionarios AprilTag). La pose sale siempre de `cv2.solvePnP` con IPPE_SQUARE.

Cadena de marcos:
    cámara (x derecha, y abajo, z adelante)
      → cámara nivelada (se quita la inclinación hacia abajo de la cámara)
      → carrito (x adelante, y izquierda), con la cámara a `cam_x`, `cam_y` del centro
      → dock (x hacia el tag, y a la izquierda), con el tag en `tag_x`, `tag_y` del dock.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from .geometria import PoseDock


@dataclass(frozen=True)
class ParamsCamara:
    fx: float
    fy: float
    cx: float
    cy: float
    distorsion: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)

    @staticmethod
    def desde_fov(ancho: int, alto: int, fov_h_deg: float) -> ParamsCamara:
        f = (ancho / 2) / math.tan(math.radians(fov_h_deg) / 2)
        return ParamsCamara(f, f, ancho / 2, alto / 2)

    def matriz(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]], float)


@dataclass(frozen=True)
class MontajeDock:
    """Medidas del carrito real y del dock. Todo en metros y grados."""

    tamano_tag: float = 0.06  # lado del cuadrado negro
    cam_x: float = 0.12  # cámara delante del centro del carrito
    cam_y: float = 0.0  # cámara a la izquierda del centro
    inclinacion_deg: float = 0.0  # cámara mirando hacia abajo (+)
    tag_x: float = 0.40  # tag delante de la cruz del dock (cam_x + 0,28 nominal)
    tag_y: float = 0.0
    yaw_deg: float = 0.0  # cámara girada hacia la izquierda del carro (+), p. ej. por el servo


@dataclass(frozen=True)
class Deteccion:
    id: int
    esquinas: np.ndarray  # 4×2, orden: sup-izq, sup-der, inf-der, inf-izq (vista de la cámara)
    margen: float = 0.0


@dataclass(frozen=True)
class MedicionTag:
    id: int
    pose: PoseDock  # carrito en el marco del dock
    distancia: float  # cámara → tag, m
    error_reproyeccion: float  # px
    margen: float


class DetectorTags:
    def __init__(self, familia: str = "tag36h11", hilos: int = 2, decimacion: float = 1.0):
        self._pupil: Any = None
        self._aruco: Any = None
        try:
            from pupil_apriltags import Detector  # type: ignore[import-not-found]

            self._pupil = Detector(families=familia, nthreads=hilos, quad_decimate=decimacion)
        except ImportError:
            dic = {
                "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
                "tag25h9": cv2.aruco.DICT_APRILTAG_25h9,
                "tag16h5": cv2.aruco.DICT_APRILTAG_16h5,
            }[familia]
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._aruco = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dic), params)

    @property
    def motor(self) -> str:
        return "pupil_apriltags" if self._pupil is not None else "cv2.aruco"

    def detectar(self, imagen: np.ndarray) -> list[Deteccion]:
        gris = cv2.cvtColor(imagen, cv2.COLOR_BGR2GRAY) if imagen.ndim == 3 else imagen
        salida: list[Deteccion] = []
        if self._pupil is not None:
            for d in self._pupil.detect(gris):
                # pupil_apriltags da las esquinas en orden inf-izq, inf-der, sup-der, sup-izq.
                c = np.asarray(d.corners, float)
                salida.append(Deteccion(int(d.tag_id), c[[3, 2, 1, 0]], float(d.decision_margin)))
            return salida
        esquinas, ids, _ = self._aruco.detectMarkers(gris)
        if ids is None:
            return salida
        for c, i in zip(esquinas, ids.flatten(), strict=True):
            salida.append(Deteccion(int(i), np.asarray(c, float).reshape(4, 2), 0.0))
        return salida


def _rot_x(angulo: float) -> np.ndarray:
    c, s = math.cos(angulo), math.sin(angulo)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def pose_tag_en_camara(
    det: Deteccion, camara: ParamsCamara, tamano: float
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """(R, t, error px) del tag en el marco de la cámara, o None si solvePnP falla."""
    h = tamano / 2
    # Marco del tag: x a la derecha, y hacia arriba, z saliendo del tag hacia la cámara.
    objeto = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    imagen = det.esquinas.astype(float)
    dist = np.array(camara.distorsion, float)
    k = camara.matriz()

    def error_de(rvec: np.ndarray, tvec: np.ndarray) -> float:
        proyectado, _ = cv2.projectPoints(objeto, rvec, tvec, k, dist)
        return float(np.mean(np.linalg.norm(proyectado.reshape(4, 2) - imagen, axis=1)))

    # Un tag plano y pequeño tiene dos soluciones parecidas. Se prueban varios métodos y se
    # queda la de menor error de reproyección (IPPE se comporta distinto según la versión
    # de OpenCV), y luego se refina con Levenberg-Marquardt.
    candidatos: list[tuple[np.ndarray, np.ndarray]] = []
    for metodo in ("SOLVEPNP_IPPE_SQUARE", "SOLVEPNP_SQPNP", "SOLVEPNP_ITERATIVE"):
        flag = getattr(cv2, metodo, None)
        if flag is None:
            continue
        try:
            n, rvecs, tvecs, _ = cv2.solvePnPGeneric(objeto, imagen, k, dist, flags=flag)
        except cv2.error:
            continue
        candidatos.extend(zip(rvecs[:n], tvecs[:n], strict=True))
    candidatos = [(r, t) for r, t in candidatos if float(np.ravel(t)[2]) > 0]
    if not candidatos:
        return None
    rvec, tvec = min(candidatos, key=lambda c: error_de(*c))
    rvec, tvec = cv2.solvePnPRefineLM(objeto, imagen, k, dist, rvec.copy(), tvec.copy())
    r, _ = cv2.Rodrigues(rvec)
    return r, tvec.reshape(3), error_de(rvec, tvec)


def pose_en_dock(r: np.ndarray, t: np.ndarray, montaje: MontajeDock) -> tuple[PoseDock, float]:
    """Pasa la pose del tag en la cámara a la pose del carrito en el dock."""
    nivel = _rot_x(-math.radians(montaje.inclinacion_deg))
    r = nivel @ r
    t = nivel @ t
    # Dirección hacia la pared (contraria a la normal del tag) vista desde la cámara.
    adelante, izquierda = -r[2, 2], r[0, 2]
    yaw = math.radians(montaje.yaw_deg)
    psi = math.atan2(izquierda, adelante) + yaw  # rumbo de la pared visto desde el carrito
    th = -psi  # rumbo del carrito en el dock
    # Tag en el marco del carrito (se deshace el giro de la cámara y se suma su posición).
    fc, lc = t[2], -t[0]
    f = math.cos(yaw) * fc - math.sin(yaw) * lc + montaje.cam_x
    l_ = math.sin(yaw) * fc + math.cos(yaw) * lc + montaje.cam_y
    c, s = math.cos(th), math.sin(th)
    dx = montaje.tag_x - (c * f - s * l_)
    dy = montaje.tag_y - (s * f + c * l_)
    return PoseDock(dx, dy, math.degrees(th)), float(math.hypot(t[0], t[2]))


class VisionDock:
    """Junta detector, cámara y montaje: imagen → mediciones de pose por tag."""

    def __init__(self, camara: ParamsCamara, montaje: MontajeDock, detector: DetectorTags):
        self.camara = camara
        self.montaje = montaje
        self.detector = detector

    def medir(self, imagen: np.ndarray, ids_validos: set[int] | None = None) -> list[MedicionTag]:
        salida: list[MedicionTag] = []
        for det in self.detector.detectar(imagen):
            if ids_validos is not None and det.id not in ids_validos:
                continue
            res = pose_tag_en_camara(det, self.camara, self.montaje.tamano_tag)
            if res is None:
                continue
            r, t, error = res
            pose, distancia = pose_en_dock(r, t, self.montaje)
            salida.append(MedicionTag(det.id, pose, distancia, error, det.margen))
        return salida


# ------------------------------------------------------------- imágenes sintéticas


def imagen_tag(tag_id: int, px_celda: int = 20, familia: int = cv2.aruco.DICT_APRILTAG_36h11):
    """Tag con su borde blanco de 1 celda (para pruebas y para imprimir)."""
    dic = cv2.aruco.getPredefinedDictionary(familia)
    tag = cv2.aruco.generateImageMarker(dic, tag_id, 8 * px_celda)
    return np.pad(tag, px_celda, constant_values=255)


def renderizar_escena(
    tag_id: int,
    pose: PoseDock,
    montaje: MontajeDock,
    camara: ParamsCamara,
    ancho: int = 640,
    alto: int = 480,
) -> np.ndarray:
    """Imagen que vería la cámara del carrito en esa pose del dock (para pruebas)."""
    th = math.radians(pose.dth)
    c, s = math.cos(th), math.sin(th)
    # Tag en el marco del carrito (inverso de pose_en_dock).
    rx, ry = montaje.tag_x - pose.dx, montaje.tag_y - pose.dy
    f = c * rx + s * ry - montaje.cam_x
    l_ = -s * rx + c * ry - montaje.cam_y
    yaw = math.radians(montaje.yaw_deg)
    fc = math.cos(yaw) * f + math.sin(yaw) * l_
    lc = -math.sin(yaw) * f + math.cos(yaw) * l_
    t_niv = np.array([-lc, 0.0, fc])
    # Normal del tag apunta al carrito: vista desde la cámara, la pared está a -th - yaw.
    psi = -th - yaw
    # Columnas: eje x del tag, eje y del tag (arriba) y normal (hacia la cámara).
    r_niv = np.column_stack(
        [[math.cos(psi), 0, math.sin(psi)], [0, -1, 0], [math.sin(psi), 0, -math.cos(psi)]]
    )
    inv = _rot_x(math.radians(montaje.inclinacion_deg))
    r = inv @ r_niv
    t = inv @ t_niv
    rvec, _ = cv2.Rodrigues(r)
    # Esquinas del tag con su borde blanco (10 celdas de 8 de lado negro).
    h = montaje.tamano_tag / 2 * 10 / 8
    objeto = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    destino, _ = cv2.projectPoints(objeto, rvec, t, camara.matriz(), np.zeros(5))
    fuente = imagen_tag(tag_id)
    n = fuente.shape[0]
    origen = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32) - 0.5
    m = cv2.getPerspectiveTransform(origen, destino.reshape(4, 2).astype(np.float32))
    fondo = np.full((alto, ancho), 150, np.uint8)
    warp = cv2.warpPerspective(fuente, m, (ancho, alto), borderValue=0)
    mascara = cv2.warpPerspective(np.full_like(fuente, 255), m, (ancho, alto), borderValue=0)
    fondo[mascara > 0] = warp[mascara > 0]
    return cv2.cvtColor(fondo, cv2.COLOR_GRAY2BGR)
