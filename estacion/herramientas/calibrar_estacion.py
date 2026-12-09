#!/usr/bin/env python3
"""Enseña al brazo las poses de una estación y las guarda en config/estaciones.yaml.

Se suelta el torque, se lleva el brazo a mano hasta la pose y se lee con Enter.

    python herramientas/calibrar_estacion.py --estacion 2 cuna
    python herramientas/calibrar_estacion.py --estacion 2 eje
    python herramientas/calibrar_estacion.py --estacion 2 almacen      # las 4 ranuras
    python herramientas/calibrar_estacion.py --estacion 2 recepcion    # las 4 ranuras
    python herramientas/calibrar_estacion.py --estacion 2 reposo
    python herramientas/calibrar_estacion.py --estacion 2 probar-cuna --dx 0.02 --dy -0.01 --dth 4

cuna: con el carrito exactamente en la cruz del dock y un cubo en su cuna, cierre la pinza
      alrededor del cubo.
eje:  igual que cuna, pero luego empuje el carrito 5 cm hacia adelante (hacia el tag) sin girarlo
      y vuelva a tomar el cubo. Con las dos lecturas sale `eje_x_dock_deg`.
probar-cuna: mueve el brazo sobre la cuna compensada para una pose dada (sin bajar), para
      verificar la compensación con el carrito corrido a propósito.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "src"))

from app_equipo.brazo_jetcobot import BrazoJetCobot  # noqa: E402
from app_equipo.configuracion import cargar, guardar_valor  # noqa: E402
from app_equipo.estrategia import cuna_compensada  # noqa: E402
from app_equipo.tipos import PoseDock  # noqa: E402


def leer_a_mano(brazo: BrazoJetCobot, texto: str) -> list[float]:
    brazo.soltar_torque()
    input(f"\n{texto}\n  Lleve el brazo a mano y pulse Enter…")
    brazo.mc.power_on()  # vuelve a dar torque para que no caiga
    for _ in range(5):
        c = brazo.leer_coords()
        if c:
            print("  leído:", [round(v, 1) for v in c])
            return [round(v, 1) for v in c]
    raise SystemExit("no se pudo leer la posición del brazo")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--estacion", type=int, required=True)
    p.add_argument("--config", default=str(RAIZ / "config" / "estaciones.yaml"))
    p.add_argument("--puerto-serie", default="/dev/ttyUSB0")
    p.add_argument("--baudios", type=int, default=1_000_000)
    p.add_argument("que", choices=["cuna", "eje", "almacen", "recepcion", "reposo", "probar-cuna"])
    p.add_argument("--dx", type=float, default=0.0)
    p.add_argument("--dy", type=float, default=0.0)
    p.add_argument("--dth", type=float, default=0.0)
    args = p.parse_args()
    ruta = Path(args.config)
    n = args.estacion
    brazo = BrazoJetCobot(args.puerto_serie, args.baudios)
    pinza = cargar(ruta, n).pinza
    brazo.pinza(pinza.abierta, pinza.velocidad)

    if args.que == "cuna":
        c = leer_a_mano(brazo, "Carrito en la cruz, cubo en la cuna: ponga la pinza alrededor.")
        guardar_valor(ruta, n, "cuna_nominal", c)
    elif args.que == "eje":
        a = leer_a_mano(brazo, "Carrito en la cruz: pinza alrededor del cubo de la cuna.")
        b = leer_a_mano(brazo, "Empuje el carrito 5 cm hacia el tag, sin girarlo: pinza otra vez.")
        dx, dy = b[0] - a[0], b[1] - a[1]
        if math.hypot(dx, dy) < 20:
            raise SystemExit(f"la cuna se movió solo {math.hypot(dx, dy):.0f} mm: repita")
        eje = round(math.degrees(math.atan2(dy, dx)), 1)
        print(f"  eje_x_dock_deg = {eje} (la cuna se movió {math.hypot(dx, dy):.0f} mm)")
        guardar_valor(ruta, n, "eje_x_dock_deg", eje)
        guardar_valor(ruta, n, "cuna_nominal", a)
    elif args.que in ("almacen", "recepcion"):
        poses = [leer_a_mano(brazo, f"Ranura {i + 1} de {args.que}: pinza alrededor del cubo.")
                 for i in range(4)]
        guardar_valor(ruta, n, args.que, poses)
    elif args.que == "reposo":
        brazo.soltar_torque()
        input("\nLleve el brazo a una pose de reposo que no estorbe al carrito y pulse Enter…")
        brazo.mc.power_on()
        a = brazo.leer_angulos()
        if not a:
            raise SystemExit("no se pudieron leer los ángulos")
        guardar_valor(ruta, n, "angulos_reposo", [round(v, 1) for v in a])
        print("  ángulos:", a)
    else:  # probar-cuna
        cfg = cargar(ruta, n)
        destino = list(cuna_compensada(cfg, PoseDock(args.dx, args.dy, args.dth)))
        destino[2] += cfg.altura_aprox_mm
        print("  voy sobre la cuna compensada:", [round(v, 1) for v in destino])
        brazo.mover_coords(destino, cfg.velocidad_fina)
    print("listo. Revise config/estaciones.yaml")


if __name__ == "__main__":
    main()
