#!/usr/bin/env python3
"""Revisa la carpeta de evidencia de una tanda antes de entregarla (sección 9 del reto).

    python herramientas/validar_evidencia.py ~/granprix_evidencia/tanda_20261202_153000

El curso anuncia `evaluacion/validador_evidencia.py`, que todavía no está en su repositorio;
este revisa lo mismo según el PDF: nombres, columnas de los CSV, un video por vuelta y el bag.
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "carrito" / "granprix_carrito"))
from granprix_carrito.nucleo.evidencia import COLUMNAS  # noqa: E402


def revisar(carpeta: Path) -> list[str]:
    problemas: list[str] = []
    for nombre, columnas in COLUMNAS.items():
        ruta = carpeta / f"{nombre}.csv"
        if not ruta.is_file():
            problemas.append(f"falta {ruta.name}")
            continue
        with ruta.open(encoding="utf-8") as f:
            lector = csv.DictReader(f)
            faltan = [c for c in columnas if c not in (lector.fieldnames or [])]
            filas = list(lector)
        if faltan:
            problemas.append(f"{ruta.name}: faltan columnas {faltan}")
        if not filas and nombre != "intervenciones":
            problemas.append(f"{ruta.name}: está vacío")
        if nombre == "vueltas":
            for fila in filas:
                v = int(fila["vuelta"])
                video = carpeta / "videos" / f"lap{v:02d}.mp4"
                if not video.is_file() or video.stat().st_size < 10_000:
                    problemas.append(f"falta el video de la vuelta {v} ({video.name})")
        if nombre == "sensores" and len(filas) > 20:
            t = [float(r["t"]) for r in filas]
            hz = (len(t) - 1) / max(1e-6, t[-1] - t[0])
            if hz < 9:
                problemas.append(f"sensores.csv a {hz:.1f} Hz (mínimo 10)")
    bags = list((carpeta / "bags").glob("*/metadata.yaml"))
    if not bags:
        problemas.append("falta el ros2 bag (bags/tanda/metadata.yaml)")
    return problemas


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    carpeta = Path(sys.argv[1]).expanduser()
    problemas = revisar(carpeta)
    for p in problemas:
        print("✗", p)
    if not problemas:
        print(f"✓ evidencia completa en {carpeta}")
    return 1 if problemas else 0


if __name__ == "__main__":
    sys.exit(main())
