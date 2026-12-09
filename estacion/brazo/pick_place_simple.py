#!/usr/bin/env python3
"""Pick and place simple del JetCobot con posiciones fijas (ángulos articulares).

Un solo archivo, sin ROS ni MQTT. Copiarlo a la raíz del repositorio del brazo y correr:

    python pick_place_simple.py leer                  # ángulos, coordenadas y pinza actuales
    python pick_place_simple.py ensenar               # enseñar las 5 poses a mano (se guardan en JSON)
    python pick_place_simple.py ensenar agarre        # enseñar solo una
    python pick_place_simple.py ir sobre_origen       # ir a una pose guardada
    python pick_place_simple.py pinza-cal             # medir pinza vacía y con cubo
    python pick_place_simple.py ciclo --n 3           # pick and place completo, con tiempos

Las poses (en este orden de enseñanza):
    reposo         brazo plegado, lejos del carro y de la mesa
    sobre_origen   encima del cubo, unos 4-5 cm más alto que el agarre
    agarre         pinza alrededor del cubo, lista para cerrar
    sobre_destino  encima de la plataforma del carro (o de la casilla destino)
    deposito       cubo apoyado en la plataforma, listo para abrir

Usa pymycobot (send_angles / get_angles / set_gripper_value). Lee puerto, baudios y clase de
configuracion/jetcobot.json si existe; si no, /dev/ttyUSB0, 1000000 y MyCobot.
Primera vez: velocidad baja (--vel 20), sin cubo, con la mano cerca del paro.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

AQUI = Path(__file__).resolve().parent
ARCHIVO = AQUI / "pick_place_poses.json"
CONFIG_BRAZO = AQUI / "configuracion" / "jetcobot.json"
POSES = ["reposo", "sobre_origen", "agarre", "sobre_destino", "deposito"]
OPCIONALES = ["transito", "alto_origen", "pre_agarre", "pre_deposito"]   # punto alto, libre de obstáculos, entre origen y destino (evita chocar con el carro)
LIMITES = [(-168, 168), (-135, 135), (-150, 150), (-145, 145), (-165, 165), (-180, 180)]
# Valores medidos el 02/12 (bitácora): abierta lee 99-100, cerrada vacía lee 19-20.
POR_DEFECTO = {"vel": 30, "pinza": {"abrir": 100, "cerrar": 20, "vel": 50, "vacia": 20,
                                    "con_pieza": None, "tol": 3}, "poses": {}}


# ------------------------------------------------------------------ datos

def cargar() -> dict:
    datos = json.loads(json.dumps(POR_DEFECTO))
    if ARCHIVO.exists():
        guardado = json.loads(ARCHIVO.read_text(encoding="utf-8"))
        datos["pinza"].update(guardado.pop("pinza", {}))
        datos.update(guardado)
    return datos


def guardar(datos: dict) -> None:
    ARCHIVO.write_text(json.dumps(datos, indent=2, ensure_ascii=False), encoding="utf-8")


# ------------------------------------------------------------------ brazo

def conectar(puerto: str | None = None, baudios: int | None = None):
    cfg = {}
    if CONFIG_BRAZO.exists():
        cfg = json.loads(CONFIG_BRAZO.read_text(encoding="utf-8"))
    puerto = puerto or cfg.get("puerto_serie") or "/dev/ttyUSB0"
    baudios = int(baudios or cfg.get("baudios") or 1_000_000)
    import pymycobot
    clase = getattr(pymycobot, cfg.get("clase", "MyCobot"), None) or getattr(pymycobot, "MyCobot280")
    return clase(puerto, baudios)


class Brazo:
    def __init__(self, mc, vel=30, vel_pinza=50):
        self.mc, self.vel, self.vel_pinza = mc, vel, vel_pinza

    def _leer(self, f, n=None, intentos=4):
        for _ in range(intentos):
            v = f()
            if isinstance(v, (list, tuple)) and (n is None or len(v) == n):
                return [float(x) for x in v]
            time.sleep(0.05)
        return None

    def angulos(self):
        return self._leer(self.mc.get_angles, 6)

    def coords(self):
        return self._leer(self.mc.get_coords, 6)

    def pinza_valor(self):
        v = self.mc.get_gripper_value()
        return None if v in (None, -1) else float(v)

    def _quieto(self, f, plazo, minimo=0.15):
        """Espera a que f() (is_moving) sea falso dos lecturas seguidas, con un mínimo y un plazo."""
        t0 = time.monotonic()
        time.sleep(minimo)
        quietas = 0
        while time.monotonic() - t0 < plazo:
            quietas = quietas + 1 if not f() else 0
            if quietas >= 2:
                return True
        return False

    def ir(self, angulos, vel=None, esperar=True, plazo=8.0):
        self.mc.send_angles(list(angulos), int(vel or self.vel))
        if esperar:
            return self._quieto(self.mc.is_moving, plazo)
        return True

    def ir_lineal(self, coords, vel=None, plazo=8.0):
        """Mueve el TCP en línea recta (send_coords, modo 1): baja y sube en vertical, sin arco."""
        self.mc.send_coords(list(coords), int(vel or self.vel), 1)
        return self._quieto(self.mc.is_moving, plazo)

    def pinza(self, valor, esperar=True, plazo=3.0):
        self.mc.set_gripper_value(int(valor), int(self.vel_pinza))
        if esperar:
            return self._quieto(self.mc.is_gripper_moving, plazo, minimo=0.2)
        return True

    def liberar(self):
        self.mc.release_all_servos()

    def bloquear(self):
        """Recupera el torque. Si el firmware no tiene focus_all_servos, reenvía la pose actual."""
        f = getattr(self.mc, "focus_all_servos", None)
        if callable(f):
            f()
            return
        a = self.angulos()
        if a:
            self.mc.send_angles(a, 15)


# ------------------------------------------------------------------ comandos

def cmd_leer(b: Brazo, datos, args):
    print("ángulos :", b.angulos())
    print("coords  :", b.coords())
    print("pinza   :", b.pinza_valor())


def cmd_ensenar(b: Brazo, datos, args):
    nombres = args.poses or POSES
    print("ATENCIÓN: al soltar el torque el brazo cae. SOSTÉNGALO con la mano antes de pulsar Enter.")
    for nombre in nombres:
        if nombre not in POSES + OPCIONALES:
            sys.exit(f"pose desconocida: {nombre} (válidas: {', '.join(POSES + OPCIONALES)})")
        input(f"\n[{nombre}] sostenga el brazo y pulse Enter para soltar el torque… ")
        b.liberar()
        input(f"[{nombre}] llévelo a mano a la pose y pulse Enter para leerla… ")
        a = b.angulos()
        if a is None:
            print("  no pude leer los ángulos; repita esta pose")
            b.bloquear()
            continue
        b.bloquear()
        fuera = [i + 1 for i, (v, (lo, hi)) in enumerate(zip(a, LIMITES)) if not lo + 3 <= v <= hi - 3]
        if fuera:
            print(f"  AVISO: articulación(es) {fuera} a menos de 3° de su límite")
        datos["poses"][nombre] = {"angulos": [round(x, 2) for x in a],
                                  "coords": b.coords()}
        guardar(datos)
        print(f"  guardada {nombre}: {datos['poses'][nombre]['angulos']}")
    print("\nlisto. Siguiente: python pick_place_simple.py pinza-cal   y luego   ciclo --vel 20")


def cmd_ir(b: Brazo, datos, args):
    p = datos["poses"].get(args.pose)
    if not p:
        sys.exit(f"{args.pose} no está enseñada")
    t0 = time.monotonic()
    if args.lineal and p.get("coords"):
        ok = b.ir_lineal(p["coords"], args.vel)
    else:
        ok = b.ir(p["angulos"], args.vel)
    print(f"{args.pose}: {'ok' if ok else 'no confirmó llegada'} en {time.monotonic() - t0:.2f} s")


def cmd_poses(b: Brazo, datos, args):
    """Muestra los ángulos de cada pose y los saltos entre poses consecutivas (para ver qué gira de más)."""
    orden = ["reposo", "sobre_origen", "agarre", "sobre_origen", "transito", "sobre_destino",
             "deposito", "sobre_destino", "transito", "reposo"]
    prev = None
    for n in orden:
        if n not in datos["poses"]:
            continue
        a = datos["poses"][n]["angulos"]
        salto = "" if prev is None else "  Δ " + " ".join(f"{x - y:+6.1f}" for x, y in zip(a, prev))
        aviso = "   <-- J6 gira mucho" if prev and abs(a[5] - prev[5]) > 60 else ""
        print(f"{n:14s}", " ".join(f"{x:7.1f}" for x in a), salto, aviso)
        prev = a


def cmd_pinza_cal(b: Brazo, datos, args):
    c = datos["pinza"]
    b.pinza(c["abrir"])
    ab = b.pinza_valor()
    input("Pinza ABIERTA y VACÍA. Enter para cerrarla… ")
    b.pinza(c["cerrar"])
    va = b.pinza_valor()
    b.pinza(c["abrir"])
    input("Ponga el CUBO entre los dedos. Enter para cerrar sobre él… ")
    b.pinza(c["cerrar"])
    cp = b.pinza_valor()
    b.pinza(c["abrir"], esperar=False)
    print(f"abierta {ab}  vacía {va}  con cubo {cp}")
    if None in (va, cp):
        sys.exit("lectura inválida; repita")
    if cp - va < 4:
        print("AVISO: con cubo casi no cambia la lectura; se DESACTIVA la detección de agarre")
        c["vacia"], c["con_pieza"] = va, None
        guardar(datos)
        return
    c["vacia"], c["con_pieza"] = va, cp
    c["tol"] = (cp - va) / 2
    guardar(datos)
    print(f"guardado: vacía {va}, con cubo {cp}; si al cerrar lee menos de {va + c['tol']:.1f} se considera vacía")


def agarro(b: Brazo, datos) -> bool | None:
    """True si la lectura de la pinza indica que hay cubo; None si no se pudo leer o no hay calibración."""
    c = datos["pinza"]
    v = b.pinza_valor()
    if v is None or c.get("con_pieza") is None:
        return None
    return v >= c["vacia"] + c["tol"]


def ciclo_una_vez(b: Brazo, datos, args) -> dict | None:
    P = {k: list(v["angulos"]) for k, v in datos["poses"].items()}
    if args.j6_fijo:                      # la muñeca no gira durante el ciclo: J6 igual al del agarre
        for k in P:
            P[k][5] = P["agarre"][5]
    c = datos["pinza"]
    t, marcas = time.monotonic(), []

    def marca(texto):
        marcas.append((texto, time.monotonic() - t))

    b.pinza(c["abrir"], esperar=False)           # se abre mientras viaja
    if "alto_origen" in P:                # el giro grande de la base se hace arriba, lejos de los cubos
        b.ir(P["alto_origen"]); marca("a alto_origen")
    b.ir(P["sobre_origen"]); marca("a sobre_origen")
    b.pinza(c["abrir"])                  # bien abierta ANTES de bajar (espera a que termine de abrir)
    t_ini_pit = time.monotonic() - t     # el brazo ya espera sobre el cubo cuando llega el carro
    def vertical(nombre, vel):
        """Tramo corto de bajada/subida: en línea recta si --lineal y hay coordenadas guardadas."""
        co = datos["poses"][nombre].get("coords")
        if args.lineal and co:
            b.ir_lineal(co, vel)
            b.ir(P[nombre], vel)   # remate por articulaciones: corrige lo que la recta no llegó a bajar
        else:
            b.ir(P[nombre], vel)

    if "pre_agarre" in P:                  # 1-2 cm sobre el cubo: el último tramo es tan corto que no hace arco
        b.ir(P["pre_agarre"], args.vel_fino)
    vertical("agarre", args.vel_fino); marca("baja al cubo")
    b.pinza(c["cerrar"]); marca("cierra pinza")
    ag = agarro(b, datos)
    if ag is False:
        b.ir(P["sobre_origen"], args.vel_fino); b.pinza(c["abrir"], esperar=False)
        marca("SIN CUBO: aborta")
        print("  ✗ la pinza cerró vacía; no sigo")
        return {"ok": False, "t": time.monotonic() - t, "marcas": marcas}
    if "pre_agarre" in P:
        b.ir(P["pre_agarre"], args.vel_fino)
    vertical("sobre_origen", args.vel_fino); marca("sube con cubo")
    if "alto_origen" in P:
        b.ir(P["alto_origen"]); marca("sube a alto_origen")
    if "transito" in P:
        b.ir(P["transito"]); marca("a tránsito (alto)")
    b.ir(P["sobre_destino"]); marca("a sobre_destino")
    if "pre_deposito" in P:
        b.ir(P["pre_deposito"], args.vel_fino)
    vertical("deposito", args.vel_fino); marca("baja a plataforma")
    if args.t_suelta is None:
        b.pinza(c["abrir"])
    else:                                  # no espera a que abra del todo: solo t_suelta s
        b.pinza(c["abrir"], esperar=False); time.sleep(args.t_suelta)
    marca("suelta")
    if "pre_deposito" in P:
        b.ir(P["pre_deposito"], args.vel_fino)
    vertical("sobre_destino", args.vel_fino); marca("sube")
    t_fin_pit = time.monotonic() - t     # el carro ya puede irse: el cubo quedó y el brazo está arriba
    if not args.sin_reposo:
        if "transito" in P:
            b.ir(P["transito"]); marca("a tránsito (alto)")
        b.ir(P["reposo"]); marca("a reposo")
    return {"ok": True, "t": time.monotonic() - t, "marcas": marcas, "agarre_confirmado": ag,
            "t_pit": t_fin_pit - t_ini_pit}


def cmd_ciclo(b: Brazo, datos, args):
    faltan = [n for n in POSES if n not in datos["poses"]]
    if faltan:
        sys.exit("faltan poses por enseñar: " + ", ".join(faltan))
    if not args.si:
        input("Zona libre, paro a mano, cubo en origen. Enter para empezar (Ctrl+C detiene)… ")
    # La primera pose se alcanza despacio por seguridad, venga de donde venga el brazo.
    r0 = list(datos["poses"]["reposo"]["angulos"])
    if args.j6_fijo:
        r0[5] = datos["poses"]["agarre"]["angulos"][5]
    b.ir(r0, min(args.vel, 25))
    totales = []
    try:
        for i in range(args.n):
            r = ciclo_una_vez(b, datos, args)
            prev = 0.0
            print(f"\nCiclo {i + 1}: {'OK' if r['ok'] else 'FALLÓ'}  total {r['t']:.2f} s"
                  f"  (agarre confirmado: {r.get('agarre_confirmado')})")
            if r["ok"]:
                print(f"   >>> tiempo dentro del pit (agarrar → soltar → subir): {r['t_pit']:.2f} s")
            for texto, tt in r["marcas"]:
                print(f"   {tt - prev:5.2f} s  {texto}")
                prev = tt
            totales.append(r["t"])
            if not r["ok"]:
                break
            if i + 1 < args.n:
                input("Devuelva el cubo al origen y pulse Enter… ") if not args.si else None
    except KeyboardInterrupt:
        b.mc.stop()
        print("\ndetenido")
    if totales:
        print(f"\nTiempo medio {sum(totales) / len(totales):.2f} s · mejor {min(totales):.2f} s · "
              f"peor {max(totales):.2f} s   (el pit entero son 10 s; aquí van solo los movimientos del brazo)")


def main(argv=None, mc=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--puerto")
    p.add_argument("--baudios", type=int)
    s = p.add_subparsers(dest="cmd", required=True)
    s.add_parser("leer")
    s.add_parser("poses")
    e = s.add_parser("ensenar"); e.add_argument("poses", nargs="*")
    i = s.add_parser("ir"); i.add_argument("pose"); i.add_argument("--vel", type=int, default=20)
    i.add_argument("--lineal", action="store_true", help="en línea recta (coordenadas)")
    pc = s.add_parser("pinza-cal")
    pc.add_argument("--cerrar", type=int, default=None, help="orden de cierre 0-100 (menor = aprieta más)")
    c = s.add_parser("ciclo")
    c.add_argument("--n", type=int, default=1)
    c.add_argument("--vel", type=int, default=None, help="velocidad de tramos largos 1-100")
    c.add_argument("--vel-fino", type=int, default=None, help="velocidad al bajar/subir con el cubo")
    c.add_argument("--vel-pinza", type=int, default=None)
    c.add_argument("--cerrar", type=int, default=None, help="orden de cierre 0-100 (menor = aprieta más)")
    c.add_argument("--j6-fijo", action="store_true",
                   help="la muñeca (J6) no gira: usa el J6 del agarre en todas las poses")
    c.add_argument("--t-suelta", type=float, default=None,
                   help="s que espera tras abrir la pinza antes de subir (p. ej. 0.5; por defecto espera a que abra)")
    c.add_argument("--abrir", type=int, default=None,
                   help="apertura de la pinza al acercarse, 0-100 (menor = menos abierta; p. ej. 60)")
    c.add_argument("--lineal", action="store_true",
                   help="bajadas y subidas en línea recta (coordenadas) en vez de por articulaciones")
    c.add_argument("--sin-reposo", action="store_true", help="termina sobre el destino (ahorra tiempo)")
    c.add_argument("--si", action="store_true", help="no pedir confirmaciones")
    args = p.parse_args(argv)

    datos = cargar()
    vel = getattr(args, "vel", None) or datos["vel"]
    if args.cmd == "ciclo":
        args.vel = vel
        args.vel_fino = args.vel_fino or max(10, vel // 2)
        datos["pinza"]["vel"] = args.vel_pinza or datos["pinza"]["vel"]
    if getattr(args, "abrir", None) is not None:
        datos["pinza"]["abrir"] = max(0, min(100, args.abrir))
        print(f"apertura de la pinza al acercarse: {datos['pinza']['abrir']}")
    if getattr(args, "cerrar", None) is not None:
        datos["pinza"]["cerrar"] = max(0, min(100, args.cerrar))
        guardar(datos)
        print(f"orden de cierre guardada: {datos['pinza']['cerrar']}")
    b = Brazo(mc or conectar(args.puerto, args.baudios), vel, datos["pinza"]["vel"])
    {"leer": cmd_leer, "poses": cmd_poses, "ensenar": cmd_ensenar, "ir": cmd_ir,
     "pinza-cal": cmd_pinza_cal, "ciclo": cmd_ciclo}[args.cmd](b, datos, args)


if __name__ == "__main__":
    main()
