"""Mensajes MQTT del carrito, según `pc-race/contrato/modelos.py` del repositorio del curso.

Sin pydantic, para no depender de él en el Pi5: se arman diccionarios con los mismos campos.
Los campos extra que agrega el equipo son opcionales en el contrato (`extra="ignore"`).
"""

from __future__ import annotations

from typing import Any

VERSION = 1
RAIZ = "granprix"


def t_estado_carrera() -> str:
    return f"{RAIZ}/carrera/estado"


def t_bandera() -> str:
    return f"{RAIZ}/carrera/bandera"


def t_turno(equipo: int) -> str:
    return f"{RAIZ}/eq{equipo:02d}/turno"


def t_telemetria(equipo: int) -> str:
    return f"{RAIZ}/eq{equipo:02d}/telemetria"


def t_evento(equipo: int) -> str:
    return f"{RAIZ}/eq{equipo:02d}/evento"


def t_vuelta(equipo: int) -> str:
    return f"{RAIZ}/eq{equipo:02d}/vuelta"


def t_solicitud(estacion: int) -> str:
    return f"{RAIZ}/estacion/{estacion}/solicitud"


def t_estado_estacion(estacion: int) -> str:
    return f"{RAIZ}/estacion/{estacion}/estado"


def t_resultado(estacion: int) -> str:
    return f"{RAIZ}/estacion/{estacion}/resultado"


def suscripciones(equipo: int) -> list[str]:
    """Lo que el carrito puede leer según la tabla de seguridad del contrato."""
    return [
        f"{RAIZ}/carrera/#",
        t_turno(equipo),
        f"{RAIZ}/estacion/+/estado",
        f"{RAIZ}/estacion/+/resultado",
    ]


def _base(ts: float, **campos: Any) -> dict[str, Any]:
    return {"v": VERSION, "ts": round(ts, 3), **campos}


def solicitud(
    ts: float, equipo: int, dock: int, dx: float, dy: float, dth: float, pieza: str | None
) -> dict[str, Any]:
    return _base(
        ts,
        equipo=equipo,
        dock=dock,
        pose={"dx": round(dx, 4), "dy": round(dy, 4), "dth": round(dth, 2)},
        pieza_trae=pieza,
    )


def telemetria(ts: float, equipo: int, **extra: Any) -> dict[str, Any]:
    return _base(ts, equipo=equipo, **extra)


def evento(
    ts: float,
    equipo: int,
    tipo: str,
    *,
    subtipo: str | None = None,
    estacion: int | None = None,
    declarada: bool = True,
    detalle: str | None = None,
) -> dict[str, Any]:
    msg = _base(ts, equipo=equipo, tipo=tipo, declarada=declarada)
    if subtipo is not None:
        msg["subtipo"] = subtipo
    if estacion is not None:
        msg["estacion"] = estacion
    if detalle:
        msg["detalle"] = detalle
    return msg


def vuelta(
    ts: float, equipo: int, numero: int, t_inicio: float, t_fin: float, estaciones: list[int],
    **extra: Any,
) -> dict[str, Any]:
    return _base(
        ts,
        equipo=equipo,
        numero=numero,
        t_inicio=round(t_inicio, 3),
        t_fin=round(t_fin, 3),
        estaciones=estaciones,
        **extra,
    )


def estacion_de_topico(topico: str) -> tuple[int, str] | None:
    """'granprix/estacion/3/resultado' → (3, 'resultado')."""
    partes = topico.split("/")
    if len(partes) == 4 and partes[0] == RAIZ and partes[1] == "estacion" and partes[2].isdigit():
        return int(partes[2]), partes[3]
    return None
