"""Adaptador del puerto BrazoJetCobot con pymycobot (JetCobot / myCobot 280).

El documento 02 deja "por confirmar" cómo se controla el brazo; esto es lo único que cambia si
el curso usa otra librería. Escrito para la API de pymycobot (send_coords, send_angles,
is_moving, get_coords, set_gripper_value, stop, release_all_servos) y todavía NO probado con
el brazo real: pruébenlo primero con `herramientas/probar_brazo.py`. El puerto serie y los
baudios dependen de la imagen de la Jetson: revisen con `ls /dev/tty*` (suele ser /dev/ttyUSB0
o /dev/ttyTHS1, a 1 000 000 baudios).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Sequence
from typing import Any

log = logging.getLogger(__name__)


def _crear_cliente(puerto: str, baudios: int) -> Any:
    try:
        from pymycobot import MyCobot280 as Cliente  # pymycobot ≥ 3.6
    except ImportError:
        from pymycobot.mycobot import MyCobot as Cliente  # versiones anteriores
    return Cliente(puerto, baudios)


class BrazoJetCobot:
    def __init__(
        self,
        puerto: str = "/dev/ttyUSB0",
        baudios: int = 1_000_000,
        t_max_movimiento: float = 8.0,
        tol_mm: float = 6.0,
        tol_grados: float = 3.0,
        t_pinza: float = 0.5,
    ):
        self.mc = _crear_cliente(puerto, baudios)
        self.t_max = t_max_movimiento
        self.tol_mm = tol_mm
        self.tol_grados = tol_grados
        self.t_pinza = t_pinza
        self._lock = threading.Lock()  # pymycobot no es seguro entre hilos
        time.sleep(0.5)
        try:
            self.mc.power_on()
        except Exception:  # noqa: BLE001 - algunas versiones no lo tienen
            pass

    # ------------------------------------------------------------- lectura

    def _llamar(self, metodo: str, *args: Any) -> Any:
        with self._lock:
            return getattr(self.mc, metodo)(*args)

    def leer_coords(self) -> list[float] | None:
        c = self._llamar("get_coords")
        return list(c) if isinstance(c, list | tuple) and len(c) == 6 else None

    def leer_angulos(self) -> list[float] | None:
        a = self._llamar("get_angles")
        return list(a) if isinstance(a, list | tuple) and len(a) == 6 else None

    def _moviendo(self) -> bool | None:
        try:
            r = self._llamar("is_moving")
        except Exception:  # noqa: BLE001
            return None
        return None if r not in (0, 1) else bool(r)

    def _esperar(self, llego: Any, que: str) -> None:
        """Espera a que el brazo llegue. Primero deja que arranque, luego mira is_moving y la
        posición; si en `t_max` no llegó, lanza TimeoutError."""
        t0 = time.monotonic()
        time.sleep(0.15)
        quieto = 0
        while time.monotonic() - t0 < self.t_max:
            if llego():
                return
            if self._moviendo() is False:
                quieto += 1
                if quieto >= 4:  # parado ~0,2 s sin llegar: se acepta (tolerancia del servo)
                    log.debug("%s: parado cerca del objetivo", que)
                    return
            else:
                quieto = 0
            time.sleep(0.05)
        raise TimeoutError(f"el brazo no llegó a {que} en {self.t_max:.0f} s")

    # ------------------------------------------------------------- mando

    def mover_coords(self, coords: Sequence[float], velocidad: int, lineal: bool = False) -> None:
        objetivo = [round(float(c), 2) for c in coords]
        self._llamar("send_coords", objetivo, int(velocidad), 1 if lineal else 0)

        def llego() -> bool:
            c = self.leer_coords()
            return c is not None and math.dist(c[:3], objetivo[:3]) <= self.tol_mm

        self._esperar(llego, f"coords {objetivo}")

    def mover_angulos(self, angulos: Sequence[float], velocidad: int) -> None:
        objetivo = [round(float(a), 2) for a in angulos]
        self._llamar("send_angles", objetivo, int(velocidad))

        def llego() -> bool:
            a = self.leer_angulos()
            return a is not None and max(abs(x - y) for x, y in zip(a, objetivo, strict=True)) \
                <= self.tol_grados

        self._esperar(llego, f"ángulos {objetivo}")

    def pinza(self, valor: int, velocidad: int) -> None:
        self._llamar("set_gripper_value", int(valor), int(velocidad))
        time.sleep(self.t_pinza)

    def detener(self) -> None:
        try:
            self._llamar("stop")
        except Exception:  # noqa: BLE001
            log.exception("no se pudo detener el brazo")

    def soltar_torque(self) -> None:
        self._llamar("release_all_servos")
