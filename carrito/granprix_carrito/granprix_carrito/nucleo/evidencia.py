"""Archivos de evidencia de la sección 9: nombres y columnas fijos.

`validar_evidencia.py` (en herramientas/) revisa lo mismo antes de entregar.
"""

from __future__ import annotations

import csv
import json
import threading
from pathlib import Path
from typing import Any

COLUMNAS: dict[str, list[str]] = {
    "sensores": ["t", "x", "y", "th", "v", "w", "ax", "ay", "az", "gx", "gy", "gz", "bateria"],
    "vueltas": ["vuelta", "inicio", "fin", "tiempo", "s1", "s2", "s3", "s4", "intervenciones",
                "valida"],
    "pits": ["vuelta", "estacion", "llegada", "tiempo_pit", "tiempo_parada",
             "error_pos_antes", "error_ang_antes",
             "error_pos_despues", "error_ang_despues", "reintentos", "cd", "ca", "pieza",
             "t_cambio"],
    "intervenciones": ["tiempo", "tipo", "origen", "descripcion"],
    "mensajes": ["t", "direccion", "topico", "contenido"],
}


class ArchivoCsv:
    """CSV de solo agregar, con cabecera, que se vacía al disco en cada fila."""

    def __init__(self, carpeta: Path, nombre: str):
        carpeta.mkdir(parents=True, exist_ok=True)
        self.ruta = carpeta / f"{nombre}.csv"
        self.columnas = COLUMNAS[nombre]
        nuevo = not self.ruta.exists() or self.ruta.stat().st_size == 0
        self._f = self.ruta.open("a", newline="", encoding="utf-8")
        self._w = csv.DictWriter(self._f, fieldnames=self.columnas, extrasaction="ignore")
        self._lock = threading.Lock()
        if nuevo:
            self._w.writeheader()
            self._f.flush()

    def escribir(self, fila: dict[str, Any]) -> None:
        fila = {k: (json.dumps(v, ensure_ascii=False) if isinstance(v, dict | list) else v)
                for k, v in fila.items()}
        with self._lock:
            self._w.writerow(fila)
            self._f.flush()

    def cerrar(self) -> None:
        with self._lock:
            self._f.close()


class Evidencia:
    """Todos los CSV de una tanda en una carpeta."""

    def __init__(self, carpeta: Path, nombres: list[str] | None = None):
        self.carpeta = carpeta
        self._archivos = {n: ArchivoCsv(carpeta, n) for n in (nombres or list(COLUMNAS))}

    def escribir(self, nombre: str, fila: dict[str, Any]) -> None:
        if nombre in self._archivos:
            self._archivos[nombre].escribir(fila)

    def cerrar(self) -> None:
        for a in self._archivos.values():
            a.cerrar()
