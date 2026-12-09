"""Tipos que comparten la estrategia del equipo y el supervisor (docs/arquitectura/02).

`BrazoJetCobot` es el puerto: la estrategia solo mueve el brazo a través de él. Todos los
movimientos son bloqueantes: vuelven cuando el brazo llegó (o lanzan una excepción).
Coordenadas como en pymycobot: [x, y, z, rx, ry, rz] en mm y grados, marco de la base del brazo.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class PoseDock:
    """Pose del carrito en el dock que mide el carrito. dx, dy en metros; dth en grados.

    Marco del dock: x hacia el tag (rumbo de llegada del carrito), y a la izquierda del carrito.
    """

    dx: float
    dy: float
    dth: float


@dataclass(frozen=True)
class ResultadoCambio:
    ok: bool
    pieza_dejo: str | None
    t_cambio: float
    error: str | None = None


class BrazoCongelado(RuntimeError):
    """El supervisor congeló el brazo (bandera roja, tiempo agotado o error)."""


class BrazoJetCobot(Protocol):
    def mover_coords(self, coords: Sequence[float], velocidad: int, lineal: bool = False) -> None:
        ...

    def mover_angulos(self, angulos: Sequence[float], velocidad: int) -> None: ...

    def pinza(self, valor: int, velocidad: int) -> None:
        """0 = cerrada, 100 = abierta."""
        ...

    def leer_coords(self) -> list[float] | None: ...

    def leer_angulos(self) -> list[float] | None: ...

    def detener(self) -> None: ...

    def soltar_torque(self) -> None: ...


class EstrategiaDeCambio(Protocol):
    def cambiar(self, pose: PoseDock, pieza_trae: str | None) -> ResultadoCambio: ...
