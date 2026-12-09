"""Pruebas de movimiento sin carrera ni broker: un tramo suelto o un acople contra un tag.

Lógica pura (sin ROS): `paso(t, odom, rumbo, tags)` devuelve (v, w). La usa el nodo
`nodos/prueba_nodo.py` y la simulación de las pruebas.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field

from .geometria import Avance, Giro, LecturaTag, Pose2D, PoseDock, Primitiva, plan_acople
from .piloto import ConfigPiloto, Ejecutor


def _mediana(m: list[PoseDock]) -> PoseDock:
    return PoseDock(statistics.median(x.dx for x in m), statistics.median(x.dy for x in m),
                    statistics.median(x.dth for x in m))


@dataclass
class PruebaMovimiento:
    """modo "tramo": gira `giro_deg` y avanza `distancia`.
    modo "acople": centra el tag en la imagen, mide, entra a la cruz y corrige hasta `intentos`
    veces.

    El giro del carrito se toma del tag una sola vez, con muchas muestras y el tag centrado, y
    desde ahí lo sigue el giróscopo: el giro que se lee de la forma de un tag pequeño es ruidoso
    (unos grados), y usarlo en cada medida hacía que el carro corrigiera hacia el lado equivocado.
    La posición sí se toma del tag en cada medida, con ese giro.
    """

    cfg: ConfigPiloto
    modo: str = "acople"
    dock: int = 1
    distancia: float = 0.5
    giro_deg: float = 0.0
    intentos: int = 3
    cd: float = 1.0
    ca: float = 1.0
    n_rumbo: int = 15  # muestras (~1 s) para fijar el giro inicial: promedian el ruido
    max_centrar: float = 6.0  # grados: con el tag más lejos del centro, primero gira hacia él
    k_fusion: float = 0.5  # cuánto corrige el tag al giro medido por el carro en cada medida
    log: list[str] = field(default_factory=list)
    terminado: bool = False
    resultado: dict[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.ej = Ejecutor(self.cfg)
        self.fase = "inicio"
        self.t_fase = 0.0
        self.t_desde = 0.0
        self.intento = 0
        self.centrados = 0
        self.odom0: Pose2D | None = None
        self.th0: float | None = None  # giro en el dock (grados) cuando el giróscopo valía r0
        self.r0 = 0.0

    def _th(self, rumbo: float) -> float:
        assert self.th0 is not None
        return self.th0 + math.degrees(rumbo - self.r0)

    def _mover(self, plan: list[Primitiva]) -> None:
        self.ej.cargar(plan, self.cd, self.ca)
        self.fase = "moviendo"
        self.log.append(f"plan: {', '.join(_txt(p) for p in plan) or '(nada)'}")

    def _medir(self, t: float) -> None:
        self.fase = "midiendo"
        self.t_fase = t
        self.t_desde = t + self.cfg.t_asentar

    def paso(self, t: float, odom: Pose2D, rumbo: float, dt: float,
             tags: list[LecturaTag]) -> tuple[float, float]:
        if self.terminado:
            return 0.0, 0.0
        if self.fase == "inicio":
            self.odom0 = odom
            if self.modo == "tramo":
                plan: list[Primitiva] = []
                if abs(self.giro_deg) > 0.1:
                    plan.append(Giro(math.radians(self.giro_deg)))
                if abs(self.distancia) > 0.001:
                    plan.append(Avance(self.distancia))
                self._mover(plan)
            else:
                self._medir(t)
            return 0.0, 0.0
        if self.fase == "moviendo":
            v, w = self.ej.paso(odom, rumbo, dt)
            if not self.ej.activo:
                if self.modo == "tramo":
                    self._fin_tramo(odom)
                else:
                    self._medir(t)
            return v, w
        if self.fase == "midiendo":
            muestras = [x for x in tags if x.id == self.dock and x.t >= self.t_desde]
            espera = t - self.t_fase
            n = self.n_rumbo if self.th0 is None else self.cfg.n_muestras
            if len(muestras) >= n or (len(muestras) >= 3 and espera > 3.0):
                self._decidir(rumbo, muestras[-n:])
            elif espera > 5.0:
                self.log.append(f"no veo el tag {self.dock}: termino")
                self.terminado = True
        return 0.0, 0.0

    def _decidir(self, rumbo: float, muestras: list[LecturaTag]) -> None:
        c = self.cfg
        rumbo_tag = statistics.median(x.rumbo_cam for x in muestras)
        giro_tag = statistics.median(x.pose.dth for x in muestras)
        # 1. Con el tag lejos del centro de la imagen la medida es mala: primero apuntar.
        if abs(rumbo_tag) > self.max_centrar and self.centrados < 3:
            self.centrados += 1
            self.log.append(f"tag a {rumbo_tag:+.1f}° del centro de la imagen: giro hacia él")
            self._mover([Giro(math.radians(rumbo_tag))])
            return
        # 2. Giro: la primera vez, del tag; después, del giróscopo con una corrección pequeña.
        if self.th0 is None:
            self.th0, self.r0 = giro_tag, rumbo
        else:
            self.th0 += self.k_fusion * (giro_tag - self._th(rumbo))
        th = self._th(rumbo)
        m = _mediana([x.con_rumbo(th) for x in muestras])
        self.log.append(f"medida {self.intento}: dx {m.dx * 100:+.1f} cm, dy {m.dy * 100:+.1f} cm,"
                        f" giro {m.dth:+.1f}° (tag dice {giro_tag:+.1f}°)  "
                        f"error {m.error_pos * 100:.1f} cm")
        if self.intento == 0:
            self.resultado["error_antes"] = m.error_pos
        self.resultado.update(error_despues=m.error_pos, ang_despues=m.dth, intentos=self.intento)
        if m.dentro(c.tol_pos, c.tol_ang):
            self.log.append(f"ACOPLADO: {m.error_pos * 100:.1f} cm y {m.dth:+.1f}° "
                            f"(reglamento ≤ 4 cm y ≤ 6°)")
            self.terminado = True
            return
        if self.intento >= self.intentos:
            self.log.append("sin acoplar tras los intentos: revisen escalas y cámara")
            self.terminado = True
            return
        self.intento += 1
        self.centrados = 0
        self._mover(plan_acople(m, c.tol_lateral, c.retroceso))

    def _fin_tramo(self, odom: Pose2D) -> None:
        assert self.odom0 is not None
        d = odom.distancia(self.odom0)
        g = math.degrees(self.ej.giro_odom)
        self.resultado.update(dist_odom=d, giro_odom=g)
        self.log.append(f"TRAMO hecho. Según el carro: avanzó {d * 100:.1f} cm y giró {g:+.1f}°. "
                        f"Mídanlo con cinta: escala = real ÷ lo que dice el carro.")
        self.terminado = True


def _txt(p: Primitiva) -> str:
    if isinstance(p, Giro):
        return f"girar {math.degrees(p.angulo):+.1f}°"
    return f"avanzar {p.distancia * 100:+.1f} cm"
