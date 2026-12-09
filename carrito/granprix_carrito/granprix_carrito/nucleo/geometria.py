"""Geometría del circuito: poses 2D, docks y plan de tramo.

Marco del mapa ("map"): origen en la esquina de la zona de 2,8 × 2,8 m, x hacia E2, y hacia E4,
ángulos en radianes, antihorario positivo. Así el recorrido E1 → E2 → E3 → E4 es antihorario.

Marco de un dock: origen en la cruz del dock, eje x en el rumbo con el que llega el carrito
(apunta hacia el tag de la pared) y eje y a la izquierda del carrito. Una pose en el dock es
(dx, dy, dth): metros, metros y grados, como en el contrato MQTT.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def envolver(angulo: float) -> float:
    """Lleva un ángulo a (-pi, pi]."""
    a = math.fmod(angulo + math.pi, 2 * math.pi)
    if a <= 0:
        a += 2 * math.pi
    return a - math.pi


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    th: float = 0.0

    def componer(self, otra: Pose2D) -> Pose2D:
        """self ∘ otra: `otra` expresada en el marco de `self`, llevada al marco padre."""
        c, s = math.cos(self.th), math.sin(self.th)
        return Pose2D(
            self.x + c * otra.x - s * otra.y,
            self.y + s * otra.x + c * otra.y,
            envolver(self.th + otra.th),
        )

    def inversa(self) -> Pose2D:
        c, s = math.cos(self.th), math.sin(self.th)
        return Pose2D(-c * self.x - s * self.y, s * self.x - c * self.y, envolver(-self.th))

    def relativa_a(self, base: Pose2D) -> Pose2D:
        """Esta pose expresada en el marco de `base`."""
        return base.inversa().componer(self)

    def distancia(self, otra: Pose2D) -> float:
        return math.hypot(self.x - otra.x, self.y - otra.y)


# Docks del reto (sección 4), en metros, con el rumbo de llegada.
# E1 llega desde E4 rumbo sur; E2 llega rumbo este; E3 rumbo norte; E4 rumbo oeste.
DOCKS: dict[int, Pose2D] = {
    1: Pose2D(0.40, 0.40, -math.pi / 2),
    2: Pose2D(2.40, 0.40, 0.0),
    3: Pose2D(2.40, 2.40, math.pi / 2),
    4: Pose2D(0.40, 2.40, math.pi),
}
ORDEN = (1, 2, 3, 4)


def siguiente_dock(n: int) -> int:
    return ORDEN[(ORDEN.index(n) + 1) % len(ORDEN)]


@dataclass(frozen=True)
class PoseDock:
    """Pose del carrito en el marco de un dock. dx, dy en metros; dth en grados."""

    dx: float
    dy: float
    dth: float

    @property
    def error_pos(self) -> float:
        return math.hypot(self.dx, self.dy)

    @property
    def error_ang(self) -> float:
        return abs(self.dth)

    def dentro(self, tol_pos: float, tol_ang: float) -> bool:
        return self.error_pos <= tol_pos and self.error_ang <= tol_ang

    def como_pose(self) -> Pose2D:
        return Pose2D(self.dx, self.dy, math.radians(self.dth))


@dataclass(frozen=True)
class LecturaTag:
    """Una detección del tag: la pose que calculó la cámara y, aparte, dónde vio el tag.

    `f`, `l`: tag en el marco del carrito (m, adelante e izquierda). Son robustos.
    `rumbo_cam`: hacia dónde está el tag visto desde la cámara (grados, + izquierda).
    El giro `pose.dth` sale de la forma del tag y es la parte ruidosa: un tag de 6 cm casi de
    frente apenas cambia de forma con unos grados de giro.
    """

    t: float
    id: int
    pose: PoseDock
    f: float
    l: float  # noqa: E741 - "l" de izquierda, como en el resto del módulo
    rumbo_cam: float

    def tag_en_dock(self) -> tuple[float, float]:
        th = math.radians(self.pose.dth)
        c, s = math.cos(th), math.sin(th)
        return (self.pose.dx + c * self.f - s * self.l, self.pose.dy + s * self.f + c * self.l)

    def con_rumbo(self, dth: float) -> PoseDock:
        """La pose del carrito si su giro en el dock es `dth` (grados) en vez del medido."""
        tx, ty = self.tag_en_dock()
        th = math.radians(dth)
        c, s = math.cos(th), math.sin(th)
        return PoseDock(tx - (c * self.f - s * self.l), ty - (s * self.f + c * self.l), dth)


def global_desde_dock(dock: int, p: PoseDock) -> Pose2D:
    return DOCKS[dock].componer(p.como_pose())


def dock_desde_global(dock: int, pose: Pose2D) -> PoseDock:
    r = pose.relativa_a(DOCKS[dock])
    return PoseDock(r.x, r.y, math.degrees(r.th))


# ------------------------------------------------------------------ primitivas y plan


@dataclass(frozen=True)
class Giro:
    angulo: float  # rad, antihorario positivo


@dataclass(frozen=True)
class Avance:
    distancia: float  # m, negativa = reversa


Primitiva = Giro | Avance


def plan_tramo(
    actual: Pose2D,
    destino: Pose2D,
    *,
    permitir_reversa: bool = False,
    giro_final: bool = True,
    min_giro: float = math.radians(0.5),
    min_avance: float = 0.004,
) -> list[Primitiva]:
    """Girar hacia el destino, avanzar la hipotenusa y girar al rumbo del destino.

    giro = atan2(Δy, Δx) − θ ; distancia = hipot(Δx, Δy). Con `permitir_reversa`, si el
    destino queda detrás (|giro| > 90°) retrocede en vez de dar media vuelta.
    """
    dx, dy = destino.x - actual.x, destino.y - actual.y
    dist = math.hypot(dx, dy)
    plan: list[Primitiva] = []
    th = actual.th
    if dist >= min_avance:
        phi = envolver(math.atan2(dy, dx) - th)
        if permitir_reversa and abs(phi) > math.pi / 2:
            phi = envolver(phi - math.pi)
            dist = -dist
        if abs(phi) >= min_giro:
            plan.append(Giro(phi))
        plan.append(Avance(dist))
        th = envolver(th + phi)
    if giro_final:
        phi2 = envolver(destino.th - th)
        if abs(phi2) >= min_giro:
            plan.append(Giro(phi2))
    return plan


def plan_acople(p: PoseDock, tol_lateral: float, retroceso: float,
                min_giro_deg: float = 1.0, min_avance: float = 0.005) -> list[Primitiva]:
    """Cómo llegar de la pose `p` (en el dock) a la cruz, según cuánto falte.

    - Lejos (más de 12 cm antes): girar hacia la cruz, avanzar y enderezar.
    - Cerca y muy corrido de lado: retroceder y volver a entrar derecho.
    - Cerca y casi alineado: enderezar en el lugar y avanzar o retroceder lo que falte.
      (Girar hacia un punto a 2 cm da giros enormes e inútiles: no se hace.)
    """
    actual = p.como_pose()
    if p.dx < -0.12:
        return plan_tramo(actual, Pose2D(), permitir_reversa=True)
    if abs(p.dy) > tol_lateral:
        atras = Pose2D(-retroceso, 0.0, 0.0)
        return plan_tramo(actual, atras, permitir_reversa=True) + [Avance(retroceso)]
    plan: list[Primitiva] = []
    if abs(p.dth) >= min_giro_deg:
        plan.append(Giro(-math.radians(p.dth)))
    if abs(p.dx) >= min_avance:
        plan.append(Avance(-p.dx))
    return plan
