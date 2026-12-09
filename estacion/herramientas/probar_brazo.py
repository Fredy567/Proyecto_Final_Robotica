#!/usr/bin/env python3
"""Primera prueba del JetCobot: conecta, lee la pose, abre y cierra la pinza y va a reposo.

    python herramientas/probar_brazo.py --puerto-serie /dev/ttyUSB0
    python herramientas/probar_brazo.py --estacion 2 --ciclo      # un cambio completo, sin carrito

`--ciclo` corre la estrategia con el carrito "perfecto" (pose 0, 0, 0) y mide el tiempo: es la
cifra que importa para el pit de 10 s.
"""

from __future__ import annotations

import argparse
import sys
import tempfile
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "src"))

from app_equipo.brazo_jetcobot import BrazoJetCobot  # noqa: E402
from app_equipo.configuracion import cargar  # noqa: E402
from app_equipo.estrategia import Almacen, EstrategiaGranPrix  # noqa: E402
from app_equipo.tipos import PoseDock  # noqa: E402


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--puerto-serie", default="/dev/ttyUSB0")
    p.add_argument("--baudios", type=int, default=1_000_000)
    p.add_argument("--estacion", type=int, default=1)
    p.add_argument("--config", default=str(RAIZ / "config" / "estaciones.yaml"))
    p.add_argument("--ciclo", action="store_true")
    p.add_argument("--trae", default=None, help="pieza que trae el carrito (A, B, C)")
    args = p.parse_args()

    brazo = BrazoJetCobot(args.puerto_serie, args.baudios)
    print("coords:", brazo.leer_coords())
    print("ángulos:", brazo.leer_angulos())
    cfg = cargar(Path(args.config), args.estacion)
    print("pinza: abrir, cerrar, abrir")
    for v in (cfg.pinza.abierta, cfg.pinza.cerrada, cfg.pinza.abierta):
        brazo.pinza(v, cfg.pinza.velocidad)
    t = time.monotonic()
    brazo.mover_angulos(cfg.angulos_reposo, cfg.velocidad)
    print(f"reposo en {time.monotonic() - t:.1f} s")

    if args.ciclo:
        almacen = Almacen(Path(tempfile.gettempdir()) / "almacen_prueba.json",
                          len(cfg.almacen), len(cfg.recepcion))
        almacen.reiniciar()
        estrategia = EstrategiaGranPrix(cfg, brazo, almacen)
        r = estrategia.cambiar(PoseDock(0, 0, 0), args.trae or cfg.pieza_recibe)
        print(f"resultado: {r}")
        if r.t_cambio > 8:
            print("¡ojo! el cambio solo ya pasa de 8 s: suba velocidades o recorte movimientos")


if __name__ == "__main__":
    main()
