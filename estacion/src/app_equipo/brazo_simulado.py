"""Brazo simulado para probar la estrategia y el supervisor sin hardware.

Registra cada orden y estima cuánto tardaría el brazo real. Con `dormir=True` espera ese
tiempo de verdad; si no, solo lo acumula en `t_sim` (útil para simular más rápido).
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Sequence


class BrazoSimulado:
    def __init__(self, dormir: bool = False, mm_por_s_a_vel_100: float = 200.0):
        self.dormir = dormir
        self.mm_s = mm_por_s_a_vel_100
        self.coords = [150.0, 0.0, 200.0, -180.0, 0.0, 0.0]
        self.angulos = [0.0] * 6
        self.pinza_valor = 100
        self.ordenes: list[tuple[str, tuple]] = []
        self.t_sim = 0.0
        self.detenido = False
        self._lock = threading.Lock()

    def _esperar(self, segundos: float) -> None:
        with self._lock:
            self.t_sim += segundos
        if self.dormir:
            time.sleep(segundos)

    def mover_coords(self, coords: Sequence[float], velocidad: int, lineal: bool = False) -> None:
        d = math.dist(self.coords[:3], list(coords)[:3])
        self.ordenes.append(("coords", (tuple(round(c, 1) for c in coords), velocidad, lineal)))
        self._esperar(0.25 + d / (self.mm_s * max(velocidad, 1) / 100))
        self.coords = [float(c) for c in coords]

    def mover_angulos(self, angulos: Sequence[float], velocidad: int) -> None:
        d = max(abs(a - b) for a, b in zip(self.angulos, angulos, strict=False))
        self.ordenes.append(("angulos", (tuple(angulos), velocidad)))
        self._esperar(0.25 + d / (90 * max(velocidad, 1) / 100))
        self.angulos = [float(a) for a in angulos]

    def pinza(self, valor: int, velocidad: int) -> None:
        self.ordenes.append(("pinza", (valor, velocidad)))
        self._esperar(0.3)
        self.pinza_valor = valor

    def leer_coords(self) -> list[float] | None:
        return list(self.coords)

    def leer_angulos(self) -> list[float] | None:
        return list(self.angulos)

    def detener(self) -> None:
        self.ordenes.append(("detener", ()))
        self.detenido = True

    def soltar_torque(self) -> None:
        self.ordenes.append(("soltar_torque", ()))
