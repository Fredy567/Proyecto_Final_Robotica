"""Estrategia del equipo: cambiar la pieza del carrito compensando su pose en el dock.

Un solo programa con el rol por estación (sección 3 del reto):
    E1 carga A · E2 cambia A por B · E3 cambia B por C · E4 descarga C

Compensación: la cuna va en el carrito a `cuna_en_carrito_mm` de su centro. Si el carrito está
en (dx, dy, dth) en el marco del dock, la cuna se corre

    Δ_dock = (dx, dy) + R(dth)·c − c          (c = cuna en el carrito)

y en el marco del brazo  Δ_brazo = R(eje_x_dock)·Δ_dock. La pinza además gira dth en rz.
"""

from __future__ import annotations

import json
import logging
import math
import time
from collections.abc import Callable, Sequence
from pathlib import Path

from .configuracion import ConfigEstacion
from .tipos import BrazoJetCobot, PoseDock, ResultadoCambio

log = logging.getLogger(__name__)


def cuna_compensada(cfg: ConfigEstacion, pose: PoseDock) -> tuple[float, ...]:
    cx, cy = cfg.cuna_en_carrito_mm
    th = math.radians(pose.dth)
    c, s = math.cos(th), math.sin(th)
    ddx = pose.dx * 1000 + (c * cx - s * cy) - cx
    ddy = pose.dy * 1000 + (s * cx + c * cy) - cy
    e = math.radians(cfg.eje_x_dock_deg)
    ce, se = math.cos(e), math.sin(e)
    bx = ce * ddx - se * ddy
    by = se * ddx + ce * ddy
    x, y, z, rx, ry, rz = cfg.cuna_nominal
    return (x + bx, y + by, z, rx, ry, rz + cfg.signo_rz * pose.dth)


class Almacen:
    """Qué ranura toca en la bandeja de piezas y en la de recepción. Persiste en disco para no
    reusar una ranura vacía si el programa se reinicia a mitad de la tanda."""

    def __init__(self, ruta: Path, n_almacen: int, n_recepcion: int):
        self.ruta = Path(ruta)
        self.n_almacen = n_almacen
        self.n_recepcion = n_recepcion
        self.estado = {"almacen": 0, "recepcion": 0}
        try:
            self.estado.update(json.loads(self.ruta.read_text(encoding="utf-8")))
        except (OSError, ValueError):
            pass

    def _guardar(self) -> None:
        self.ruta.parent.mkdir(parents=True, exist_ok=True)
        self.ruta.write_text(json.dumps(self.estado), encoding="utf-8")

    def siguiente(self, bandeja: str) -> int | None:
        limite = self.n_almacen if bandeja == "almacen" else self.n_recepcion
        i = self.estado[bandeja]
        return i if i < limite else None

    def usar(self, bandeja: str) -> None:
        self.estado[bandeja] += 1
        self._guardar()

    def reiniciar(self) -> None:
        self.estado = {"almacen": 0, "recepcion": 0}
        self._guardar()


class EstrategiaGranPrix:
    def __init__(
        self,
        cfg: ConfigEstacion,
        brazo: BrazoJetCobot,
        almacen: Almacen,
        reloj: Callable[[], float] = time.monotonic,
        dormir: Callable[[float], None] = time.sleep,
    ):
        self.cfg = cfg
        self.brazo = brazo
        self.almacen = almacen
        self.reloj = reloj
        self.dormir = dormir

    # ------------------------------------------------------------ movimientos

    def _arriba(self, p: Sequence[float], altura: float | None = None) -> list[float]:
        q = list(p)
        q[2] += self.cfg.altura_aprox_mm if altura is None else altura
        return q

    def _tomar(self, p: Sequence[float]) -> None:
        c = self.cfg
        self.brazo.pinza(c.pinza.abierta, c.pinza.velocidad)
        self.brazo.mover_coords(self._arriba(p), c.velocidad)
        self.brazo.mover_coords(p, c.velocidad_fina, lineal=True)
        self.brazo.pinza(c.pinza.cerrada, c.pinza.velocidad)
        self.dormir(c.t_pinza)
        self.brazo.mover_coords(self._arriba(p), c.velocidad_fina, lineal=True)

    def _dejar(self, p: Sequence[float], altura_salida: float | None = None) -> None:
        c = self.cfg
        self.brazo.mover_coords(self._arriba(p), c.velocidad)
        self.brazo.mover_coords(p, c.velocidad_fina, lineal=True)
        self.brazo.pinza(c.pinza.abierta, c.pinza.velocidad)
        self.dormir(c.t_pinza)
        self.brazo.mover_coords(self._arriba(p, altura_salida), c.velocidad_fina, lineal=True)

    # ------------------------------------------------------------- cambio

    def cambiar(self, pose: PoseDock, pieza_trae: str | None) -> ResultadoCambio:
        c = self.cfg
        t0 = self.reloj()
        cuna = cuna_compensada(c, pose)
        log.info("E%d %s: pose %s, trae %s, cuna %s", c.numero, c.rol, pose, pieza_trae,
                 [round(v, 1) for v in cuna])

        def fin(ok: bool, pieza: str | None, error: str | None = None) -> ResultadoCambio:
            return ResultadoCambio(ok, pieza, round(self.reloj() - t0, 2), error)

        # Antes de mover nada: ¿hay dónde dejar y qué entregar?
        if c.rol in ("cambiar", "descargar") and pieza_trae is not None:
            if self.almacen.siguiente("recepcion") is None:
                return fin(False, pieza_trae, "bandeja de recepción llena")
        if c.rol in ("cargar", "cambiar") and self.almacen.siguiente("almacen") is None:
            return fin(False, pieza_trae, "almacén vacío")
        if pieza_trae is not None and c.pieza_recibe and pieza_trae != c.pieza_recibe:
            log.warning("E%d esperaba %s y el carrito dice %s", c.numero, c.pieza_recibe,
                        pieza_trae)

        # 1. Retirar la pieza del carrito.
        if c.rol in ("cambiar", "descargar") and pieza_trae is not None:
            i = self.almacen.siguiente("recepcion")
            assert i is not None
            self._tomar(cuna)
            self._dejar(c.recepcion[i])
            self.almacen.usar("recepcion")

        # 2. Poner la pieza nueva.
        if c.rol in ("cargar", "cambiar"):
            i = self.almacen.siguiente("almacen")
            assert i is not None
            self._tomar(c.almacen[i])
            self.almacen.usar("almacen")
            # Tras dejar la pieza sube a una altura que libra al carrito: así el resultado sale
            # sin esperar a que el brazo vuelva a reposo y el carrito arranca antes.
            self._dejar(cuna, c.altura_salida_mm)
            entregada: str | None = c.pieza_entrega
        else:
            entregada = None

        if c.volver_a_reposo:
            self.brazo.mover_angulos(c.angulos_reposo, c.velocidad)
        return fin(True, entregada)
