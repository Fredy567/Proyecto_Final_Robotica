"""Configuración de las 4 estaciones: roles, poses enseñadas y parámetros de la pinza."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

ROLES = ("cargar", "cambiar", "descargar")


@dataclass(frozen=True)
class Pinza:
    abierta: int = 80
    cerrada: int = 20
    velocidad: int = 80


@dataclass(frozen=True)
class ConfigEstacion:
    numero: int
    rol: str
    pieza_recibe: str | None  # la que trae el carrito (None en E1)
    pieza_entrega: str | None  # la que deja en el carrito (None en E4)
    cuna_nominal: tuple[float, ...]  # [x, y, z, rx, ry, rz] con el carrito en la cruz del dock
    eje_x_dock_deg: float  # dirección del eje x del dock (rumbo del carrito) en el marco del brazo
    almacen: tuple[tuple[float, ...], ...] = ()
    recepcion: tuple[tuple[float, ...], ...] = ()
    angulos_reposo: tuple[float, ...] = (0, 0, 0, 0, 0, 0)
    cuna_en_carrito_mm: tuple[float, float] = (0.0, -110.0)  # x adelante, y izquierda
    altura_aprox_mm: float = 40.0
    altura_salida_mm: float = 60.0
    velocidad: int = 70
    velocidad_fina: int = 35
    signo_rz: float = 1.0
    pinza: Pinza = field(default_factory=Pinza)
    t_pinza: float = 0.6
    caja_mm: dict[str, tuple[float, float]] = field(default_factory=dict)
    volver_a_reposo: bool = False


def _tupla(v: Any) -> tuple[float, ...]:
    return tuple(float(x) for x in v)


def cargar(ruta: Path, numero: int) -> ConfigEstacion:
    datos = yaml.safe_load(Path(ruta).read_text(encoding="utf-8"))
    comun: dict[str, Any] = dict(datos.get("comun", {}))
    propio: dict[str, Any] = dict(datos["estaciones"][numero])
    d = {**comun, **propio}
    if d["rol"] not in ROLES:
        raise ValueError(f"E{numero}: rol {d['rol']!r} no es uno de {ROLES}")
    pinza = Pinza(**d.get("pinza", {}))
    caja = {k: (float(v[0]), float(v[1])) for k, v in d.get("caja_mm", {}).items()}
    return ConfigEstacion(
        numero=numero,
        rol=d["rol"],
        pieza_recibe=d.get("pieza_recibe"),
        pieza_entrega=d.get("pieza_entrega"),
        cuna_nominal=_tupla(d["cuna_nominal"]),
        eje_x_dock_deg=float(d["eje_x_dock_deg"]),
        almacen=tuple(_tupla(p) for p in d.get("almacen", [])),
        recepcion=tuple(_tupla(p) for p in d.get("recepcion", [])),
        angulos_reposo=_tupla(d.get("angulos_reposo", [0, 0, 0, 0, 0, 0])),
        cuna_en_carrito_mm=(float(d.get("cuna_en_carrito_mm", [0, -110])[0]),
                            float(d.get("cuna_en_carrito_mm", [0, -110])[1])),
        altura_aprox_mm=float(d.get("altura_aprox_mm", 40)),
        altura_salida_mm=float(d.get("altura_salida_mm", 60)),
        velocidad=int(d.get("velocidad", 70)),
        velocidad_fina=int(d.get("velocidad_fina", 35)),
        signo_rz=float(d.get("signo_rz", 1.0)),
        pinza=pinza,
        t_pinza=float(d.get("t_pinza", 0.6)),
        caja_mm=caja,
        volver_a_reposo=bool(d.get("volver_a_reposo", False)),
    )


def guardar_valor(ruta: Path, numero: int, clave: str, valor: Any) -> None:
    """Escribe un valor de una estación en el YAML (lo usa la herramienta de calibración)."""
    ruta = Path(ruta)
    datos = yaml.safe_load(ruta.read_text(encoding="utf-8"))
    datos["estaciones"][numero][clave] = valor
    ruta.write_text(yaml.safe_dump(datos, sort_keys=False, allow_unicode=True), encoding="utf-8")
