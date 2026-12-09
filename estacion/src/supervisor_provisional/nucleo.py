"""Supervisor de estación PROVISIONAL, según docs/arquitectura/02-jetcobot-estacion.md.

El supervisor es del curso y todavía no está escrito (estacion/README.md: "Pendiente"). Este
sirve para que el equipo pruebe su estrategia de punta a punta con el carrito y Race Control.
Cuando el curso publique el suyo, el equipo solo entrega `app_equipo/`.

No importa MQTT: recibe mensajes ya decodificados y devuelve lo que hay que publicar.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Callable, Sequence
from concurrent.futures import Future
from dataclasses import dataclass
from typing import Any, Protocol

from app_equipo.tipos import BrazoCongelado, BrazoJetCobot, PoseDock, ResultadoCambio

log = logging.getLogger(__name__)

LIBRE, ESPERANDO, CAMBIANDO, LISTA, OFFLINE = "LIBRE", "ESPERANDO", "CAMBIANDO", "LISTA", "OFFLINE"
FASES_CON_TURNO = ("calentamiento", "carrera")
Publicacion = tuple[str, dict[str, Any], int, bool]


class BrazoConFreno:
    """Envuelve el brazo: el supervisor lo congela y vigila la caja de trabajo y la velocidad.

    Hace de "guardián" mientras el curso no entregue el suyo.
    """

    def __init__(self, brazo: BrazoJetCobot, caja: dict[str, tuple[float, float]] | None = None,
                 vel_max: int = 80):
        self.brazo = brazo
        self.caja = caja or {}
        self.vel_max = vel_max
        self.congelado = False

    def congelar(self, soltar_torque: bool = False) -> None:
        self.congelado = True
        self.brazo.detener()
        if soltar_torque:
            self.brazo.soltar_torque()

    def liberar(self) -> None:
        self.congelado = False

    def _revisar(self) -> None:
        if self.congelado:
            raise BrazoCongelado("brazo congelado por el supervisor")

    def mover_coords(self, coords: Sequence[float], velocidad: int, lineal: bool = False) -> None:
        self._revisar()
        for eje, valor in zip("xyz", coords[:3], strict=True):
            if eje in self.caja and not self.caja[eje][0] <= valor <= self.caja[eje][1]:
                raise ValueError(f"{eje}={valor:.0f} mm fuera de la caja {self.caja[eje]}")
        self.brazo.mover_coords(coords, min(velocidad, self.vel_max), lineal)
        self._revisar()

    def mover_angulos(self, angulos: Sequence[float], velocidad: int) -> None:
        self._revisar()
        self.brazo.mover_angulos(angulos, min(velocidad, self.vel_max))
        self._revisar()

    def pinza(self, valor: int, velocidad: int) -> None:
        self._revisar()
        self.brazo.pinza(valor, velocidad)

    def leer_coords(self) -> list[float] | None:
        return self.brazo.leer_coords()

    def leer_angulos(self) -> list[float] | None:
        return self.brazo.leer_angulos()

    def detener(self) -> None:
        self.brazo.detener()

    def soltar_torque(self) -> None:
        self.brazo.soltar_torque()


class Ejecutor(Protocol):
    def submit(self, fn: Callable[..., ResultadoCambio], *args: Any) -> Future[ResultadoCambio]:
        ...


@dataclass
class ConfigSupervisor:
    estacion: int
    tol_pos: float = 0.04
    tol_ang: float = 6.0
    t_max_cambio: float = 25.0
    t_lista: float = 2.0
    periodo_latido: float = 1.0
    equipo_por_defecto: int | None = None  # si nadie asigna turno
    soltar_torque_en_roja: bool = False


class SupervisorEstacion:
    def __init__(self, cfg: ConfigSupervisor, estrategia: Any, freno: BrazoConFreno,
                 ejecutor: Ejecutor):
        self.cfg = cfg
        self.estrategia = estrategia
        self.freno = freno
        self.ejecutor = ejecutor
        self.estado = LIBRE
        self.turno_estacion: int | None = None
        self._turno_estacion_visto = False
        self.fase = "pendiente"
        self.equipos: list[int] = []
        self.roja = False
        self._tarea: Future[ResultadoCambio] | None = None
        self._equipo_actual: int | None = None
        self._t_inicio = 0.0
        self._t_lista = 0.0
        self._t_latido = -1e9
        self._out: list[Publicacion] = []

    # ------------------------------------------------------------- tópicos

    @property
    def base(self) -> str:
        return f"granprix/estacion/{self.cfg.estacion}"

    def suscripciones(self) -> list[str]:
        return ["granprix/carrera/#", f"{self.base}/#"]

    def ultima_voluntad(self) -> tuple[str, dict[str, Any]]:
        return f"{self.base}/estado", {"v": 1, "ts": 0, "estado": OFFLINE}

    # ------------------------------------------------------------- turno

    def equipo_con_turno(self) -> int | list[int] | None:
        """Quién puede pedir pit. El contrato tiene `estacion/<n>/turno`, pero Race Control
        todavía no lo publica: entonces vale cualquier equipo de la tanda en curso."""
        if self._turno_estacion_visto:
            return self.turno_estacion
        if self.fase in FASES_CON_TURNO and self.equipos:
            return list(self.equipos)
        return self.cfg.equipo_por_defecto

    def _puede(self, equipo: int) -> bool:
        turno = self.equipo_con_turno()
        if isinstance(turno, list):
            return equipo in turno
        return turno is not None and equipo == turno

    # ------------------------------------------------------------ entrada

    def recibir(self, t: float, topico: str, msg: dict[str, Any]) -> None:
        if topico == "granprix/carrera/estado":
            self.fase = str(msg.get("fase", self.fase))
            self.equipos = [int(e) for e in msg.get("equipos", [])]
            self._roja(t, self.fase == "roja")
        elif topico == "granprix/carrera/bandera":
            self._roja(t, msg.get("bandera") == "roja")
        elif topico == f"{self.base}/turno":
            self._turno_estacion_visto = True
            eq = msg.get("equipo")
            self.turno_estacion = int(eq) if eq is not None else None
        elif topico == f"{self.base}/solicitud":
            self._solicitud(t, msg)

    def _roja(self, t: float, roja: bool) -> None:
        if roja and not self.roja:
            log.warning("bandera roja: congelo el brazo")
            self.freno.congelar(self.cfg.soltar_torque_en_roja)
        elif not roja and self.roja and self.estado != CAMBIANDO:
            self.freno.liberar()
        self.roja = roja

    def _rechazar(self, t: float, equipo: Any, motivo: str) -> None:
        log.info("solicitud rechazada (equipo %s): %s", equipo, motivo)
        self._publicar("resultado", {"v": 1, "ts": round(t, 3), "equipo": equipo, "ok": False,
                                     "motivo": motivo})

    def _solicitud(self, t: float, msg: dict[str, Any]) -> None:
        equipo = msg.get("equipo")
        try:
            pose_d = msg["pose"]
            pose = PoseDock(float(pose_d["dx"]), float(pose_d["dy"]), float(pose_d["dth"]))
            equipo = int(equipo)  # type: ignore[arg-type]
        except (KeyError, TypeError, ValueError):
            self._rechazar(t, equipo, "solicitud mal formada")
            return
        if msg.get("dock") not in (None, self.cfg.estacion):
            self._rechazar(t, equipo, "dock no coincide con la estación")
        elif not self._puede(equipo):
            self._rechazar(t, equipo, "el equipo no tiene el turno")
        elif self.roja:
            self._rechazar(t, equipo, "bandera roja")
        elif self.estado != ESPERANDO:
            self._rechazar(t, equipo, f"estación en {self.estado}")
        elif math.hypot(pose.dx, pose.dy) > self.cfg.tol_pos or abs(pose.dth) > self.cfg.tol_ang:
            self._rechazar(t, equipo, "pose fuera de tolerancia")
        else:
            self.freno.liberar()
            self._equipo_actual = equipo
            self._t_inicio = t
            self._tarea = self.ejecutor.submit(self.estrategia.cambiar, pose,
                                               msg.get("pieza_trae"))
            self._cambiar(t, CAMBIANDO)

    # --------------------------------------------------------------- paso

    def paso(self, t: float) -> list[Publicacion]:
        if self.estado == CAMBIANDO:
            self._vigilar_cambio(t)
        elif self.estado == LISTA and t - self._t_lista >= self.cfg.t_lista:
            self._cambiar(t, self._estado_reposo())
        elif self.estado in (LIBRE, ESPERANDO):
            reposo = self._estado_reposo()
            if reposo != self.estado:
                self._cambiar(t, reposo)
        if t - self._t_latido >= self.cfg.periodo_latido:
            self._publicar_estado(t)
        out, self._out = self._out, []
        return out

    def _estado_reposo(self) -> str:
        return ESPERANDO if self.equipo_con_turno() not in (None, []) and not self.roja else LIBRE

    def _vigilar_cambio(self, t: float) -> None:
        tarea = self._tarea
        assert tarea is not None
        if tarea.done():
            try:
                r = tarea.result()
            except BrazoCongelado as e:
                r = ResultadoCambio(False, None, round(t - self._t_inicio, 2), str(e))
            except Exception as e:  # noqa: BLE001 - un error del equipo no tumba al supervisor
                log.exception("error en la estrategia")
                self.freno.congelar()
                r = ResultadoCambio(False, None, round(t - self._t_inicio, 2),
                                    f"{type(e).__name__}: {e}")
            self._terminar(t, r)
        elif t - self._t_inicio > self.cfg.t_max_cambio:
            log.error("la estrategia superó %.0f s: congelo el brazo", self.cfg.t_max_cambio)
            self.freno.congelar()
            self._terminar(t, ResultadoCambio(False, None, round(t - self._t_inicio, 2),
                                              "tiempo máximo del cambio"))

    def _terminar(self, t: float, r: ResultadoCambio) -> None:
        msg: dict[str, Any] = {"v": 1, "ts": round(t, 3), "equipo": self._equipo_actual,
                               "ok": r.ok, "pieza_dejo": r.pieza_dejo, "t_cambio": r.t_cambio}
        if r.error:
            msg["motivo"] = r.error
        self._publicar("resultado", msg)
        self._tarea = None
        self._t_lista = t
        self._cambiar(t, LISTA)

    # ---------------------------------------------------------- publicar

    def _cambiar(self, t: float, estado: str) -> None:
        if estado != self.estado:
            log.info("E%d: %s → %s", self.cfg.estacion, self.estado, estado)
            self.estado = estado
            self._publicar_estado(t)

    def _publicar_estado(self, t: float) -> None:
        self._t_latido = t
        self._out.append((f"{self.base}/estado", {"v": 1, "ts": round(t, 3),
                                                  "estado": self.estado}, 1, True))

    def _publicar(self, canal: str, msg: dict[str, Any]) -> None:
        self._out.append((f"{self.base}/{canal}", msg, 1, False))
