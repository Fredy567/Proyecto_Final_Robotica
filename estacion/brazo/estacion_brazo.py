#!/usr/bin/env python3
"""Estación real con el JetCobot: escucha la solicitud del carro por MQTT y hace el pick and place.

Va en la Jetson, junto a pick_place_simple.py y su pick_place_poses.json. No necesita paho
(trae un cliente MQTT mínimo). El broker es el del carro (pista_local, 10.42.0.1:1883).

    python3 estacion_brazo.py --broker 10.42.0.1 --estacion 1
    python3 estacion_brazo.py --sin-brazo --broker 127.0.0.1      # prueba sin mover nada

Qué hace:
  1. Lleva el brazo a la espera: abierto, sobre el cubo (sobre_origen).
  2. Publica granprix/estacion/N/estado = ESPERANDO (cada 2 s).
  3. Al llegar granprix/estacion/N/solicitud con la pose del carro dentro de tolerancia:
     estado CAMBIANDO → agarra el cubo → lo deja sobre el carro → publica
     granprix/estacion/N/resultado {ok, pieza_dejo, t_cambio} → estado LISTA.
  4. Pasados t_salida segundos (el carro ya se fue) vuelve a la espera.
Solo cubre UNA recogida y UNA entrega (lo que enseñó pick_place_simple): es la E1 (carga A).
Hay que poner un cubo en el origen antes de cada vuelta.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pick_place_simple as pp  # noqa: E402

RAIZ = "granprix"


# ------------------------------------------------------------------ MQTT mínimo (3.1.1)

def _s(x: str | bytes) -> bytes:
    b = x.encode() if isinstance(x, str) else x
    return struct.pack("!H", len(b)) + b


def _pkt(cab: int, cuerpo: bytes) -> bytes:
    n, largo = len(cuerpo), bytearray()
    while True:
        d, n = n % 128, n // 128
        largo.append(d | (0x80 if n else 0))
        if not n:
            break
    return bytes([cab]) + bytes(largo) + cuerpo


class MQTT:
    def __init__(self, host, puerto, id_, al_mensaje, voluntad=None):
        self.host, self.puerto, self.id, self.cb, self.voluntad = host, puerto, id_, al_mensaje, voluntad
        self.sock = None
        self.subs: list[str] = []
        self.lock = threading.Lock()
        self.pid = 0
        self.vivo = True
        self.conectado = threading.Event()

    def _enviar(self, datos: bytes) -> None:
        with self.lock:
            if self.sock is None:
                raise OSError("sin conexión")
            self.sock.sendall(datos)

    def _leer(self, n: int) -> bytes:
        b = b""
        while len(b) < n:
            c = self.sock.recv(n - len(b))
            if not c:
                raise ConnectionError("cerrado")
            b += c
        return b

    def _conectar(self) -> None:
        self.sock = socket.create_connection((self.host, self.puerto), timeout=5)
        self.sock.settimeout(None)
        banderas, cuerpo = 0x02, b""
        if self.voluntad:
            t, c = self.voluntad
            banderas |= 0x04 | 0x20 | (1 << 3)          # will, retain, qos 1
            cuerpo += _s(t) + _s(c)
        self.sock.sendall(_pkt(0x10, _s("MQTT") + bytes([4, banderas]) + struct.pack("!H", 30)
                               + _s(self.id) + cuerpo))
        cab = self._leer(1)[0]
        largo = self._leer(1)[0]
        d = self._leer(largo)
        if cab >> 4 != 2 or d[1] != 0:
            raise ConnectionError(f"el broker rechazó la conexión ({d!r})")
        for f in self.subs:
            self.pid += 1
            self._enviar(_pkt(0x82, struct.pack("!H", self.pid) + _s(f) + b"\x01"))
        self.conectado.set()

    def suscribir(self, filtro: str) -> None:
        self.subs.append(filtro)

    def publicar(self, topico: str, msg: dict, retener=False) -> None:
        try:
            self._enviar(_pkt(0x30 | (1 if retener else 0), _s(topico) + json.dumps(msg).encode()))
        except OSError:
            pass

    def correr(self) -> None:
        ultimo_ping = time.time()
        while self.vivo:
            try:
                self._conectar()
                print(f"[mqtt] conectado a {self.host}:{self.puerto}", flush=True)
                self.sock.settimeout(1.0)
                while self.vivo:
                    try:
                        cab = self._leer(1)[0]
                    except socket.timeout:
                        if time.time() - ultimo_ping > 15:
                            self._enviar(_pkt(0xC0, b""))
                            ultimo_ping = time.time()
                        continue
                    mult, largo = 1, 0
                    while True:
                        d = self._leer(1)[0]
                        largo += (d & 127) * mult
                        mult *= 128
                        if not d & 128:
                            break
                    cuerpo = self._leer(largo) if largo else b""
                    if cab >> 4 == 3:                                   # PUBLISH
                        qos = (cab >> 1) & 3
                        n = struct.unpack_from("!H", cuerpo, 0)[0]
                        topico = cuerpo[2:2 + n].decode()
                        i = 2 + n
                        if qos:
                            self._enviar(_pkt(0x40, cuerpo[i:i + 2]))   # PUBACK
                            i += 2
                        try:
                            self.cb(topico, json.loads(cuerpo[i:].decode()))
                        except (ValueError, UnicodeDecodeError):
                            pass
            except (OSError, ConnectionError) as e:
                self.conectado.clear()
                with self.lock:
                    self.sock = None
                print(f"[mqtt] sin broker ({e}); reintento en 2 s", flush=True)
                time.sleep(2)

    def cerrar(self) -> None:
        self.vivo = False
        try:
            self._enviar(_pkt(0xE0, b""))
        except OSError:
            pass


# ------------------------------------------------------------------ brazo

class BrazoFalso:
    """Sustituye a pymycobot para probar el enlace sin mover nada."""
    def __init__(self):
        self._t = 0.0
        self._g = 100

    def get_angles(self): return [0] * 6
    def get_coords(self): return [0] * 6
    def send_angles(self, a, v): self._t = time.time() + 0.3
    def send_coords(self, c, v, m): self._t = time.time() + 0.3
    def is_moving(self): return 1 if time.time() < self._t else 0
    def get_gripper_value(self): return 19 if self._g < 50 else 100
    def set_gripper_value(self, v, s): self._g = v; self._t = time.time() + 0.3
    def is_gripper_moving(self): return 1 if time.time() < self._t else 0
    def stop(self): pass


class Estacion:
    def __init__(self, args, brazo, datos):
        self.a, self.b, self.datos = args, brazo, datos
        self.P = {k: v["angulos"] for k, v in datos["poses"].items()}
        self.base = f"{RAIZ}/estacion/{args.estacion}"
        self.estado = "LIBRE"
        self.ocupada = threading.Lock()
        self.roja = False
        self.mqtt = MQTT(args.broker, args.puerto, f"brazo_e{args.estacion}", self.al_mensaje,
                         (f"{self.base}/estado", json.dumps({"v": 1, "ts": 0, "estado": "OFFLINE"})))
        self.mqtt.suscribir(f"{self.base}/solicitud")
        self.mqtt.suscribir(f"{RAIZ}/carrera/bandera")
        self.mqtt.suscribir(f"{RAIZ}/carrera/estado")

    # ---- publicar
    def publicar_estado(self, estado=None):
        self.estado = estado or self.estado
        self.mqtt.publicar(f"{self.base}/estado",
                           {"v": 1, "ts": round(time.time(), 3), "estado": self.estado}, True)

    # ---- movimientos
    def ir(self, nombre, vel=None):
        if nombre in self.P:
            self.b.ir(self.P[nombre], vel)

    def ir_rapido(self, nombre):                      # tramos largos
        self.ir(nombre, self.a.vel)

    def ir_fino(self, nombre):                        # bajadas y subidas con el cubo
        self.ir(nombre, self.a.vel_fino)

    def a_espera(self):
        """Pinza abierta y brazo sobre el cubo, listo para cuando llegue el carro."""
        c = self.datos["pinza"]
        self.b.pinza(c["abrir"], esperar=False)
        for n in ("alto_origen", "sobre_origen"):
            self.ir_rapido(n)

    def transferir(self) -> tuple[bool, str]:
        c = self.datos["pinza"]
        if "pre_agarre" in self.P:
            self.ir_fino("pre_agarre")
        self.ir_fino("agarre")
        self.b.pinza(c["cerrar"])
        if pp.agarro(self.b, self.datos) is False:
            self.ir_fino("sobre_origen")
            self.b.pinza(c["abrir"], esperar=False)
            return False, "agarre en vacío (no hay cubo en el origen)"
        if "pre_agarre" in self.P:
            self.ir_fino("pre_agarre")
        self.ir_fino("sobre_origen")
        for n in ("alto_origen", "transito", "sobre_destino"):
            self.ir_rapido(n)
        if "pre_deposito" in self.P:
            self.ir_fino("pre_deposito")
        self.ir_fino("deposito")
        self.b.pinza(c["abrir"], esperar=False)
        time.sleep(self.a.t_suelta)
        self.ir_fino("sobre_destino")
        return True, ""

    def ciclo(self, msg):
        t0 = time.time()
        with self.ocupada:
            self.publicar_estado("CAMBIANDO")
            try:
                ok, motivo = self.transferir()
            except Exception as e:  # noqa: BLE001 - un fallo del brazo no debe tumbar la estación
                ok, motivo = False, f"{type(e).__name__}: {e}"
                try:
                    self.b.mc.stop()
                except Exception:  # noqa: BLE001
                    pass
            r = {"v": 1, "ts": round(time.time(), 3), "equipo": msg.get("equipo"), "ok": ok,
                 "pieza_dejo": self.a.pieza_dejo if ok else None,
                 "t_cambio": round(time.time() - t0, 2)}
            if motivo:
                r["motivo"] = motivo
            self.mqtt.publicar(f"{self.base}/resultado", r)
            print(f"[E{self.a.estacion}] resultado ok={ok} t={r['t_cambio']} s {motivo}", flush=True)
            self.publicar_estado("LISTA")
            if ok:
                time.sleep(self.a.t_salida)           # el carro se va; recién entonces el brazo vuelve
                try:
                    for n in ("transito", "alto_origen", "sobre_origen"):
                        self.ir_rapido(n)
                    self.b.pinza(self.datos["pinza"]["abrir"], esperar=False)
                except Exception as e:  # noqa: BLE001
                    print(f"[E{self.a.estacion}] no pude volver a la espera: {e}", flush=True)
            self.publicar_estado("ESPERANDO")

    # ---- entrada MQTT
    def rechazar(self, msg, motivo):
        print(f"[E{self.a.estacion}] solicitud rechazada: {motivo}", flush=True)
        self.mqtt.publicar(f"{self.base}/resultado",
                           {"v": 1, "ts": round(time.time(), 3), "equipo": msg.get("equipo"),
                            "ok": False, "motivo": motivo})

    def al_mensaje(self, topico, msg):
        if topico == f"{RAIZ}/carrera/bandera":
            roja = msg.get("bandera") == "roja"
            if roja and not self.roja:
                print("[bandera roja] detengo el brazo", flush=True)
                try:
                    self.b.mc.stop()
                except Exception:  # noqa: BLE001
                    pass
            self.roja = roja
        elif topico == f"{self.base}/solicitud":
            try:
                p = msg["pose"]
                dx, dy, dth = float(p["dx"]), float(p["dy"]), float(p["dth"])
            except (KeyError, TypeError, ValueError):
                return self.rechazar(msg, "solicitud mal formada")
            if msg.get("dock") not in (None, self.a.estacion):
                return self.rechazar(msg, "dock no coincide con la estación")
            if self.roja:
                return self.rechazar(msg, "bandera roja")
            if math.hypot(dx, dy) > self.a.tol_pos or abs(dth) > self.a.tol_ang:
                return self.rechazar(msg, "pose fuera de tolerancia")
            if self.ocupada.locked():
                return self.rechazar(msg, "estación ocupada")
            print(f"[E{self.a.estacion}] solicitud: dx={dx:+.3f} dy={dy:+.3f} dth={dth:+.1f}", flush=True)
            threading.Thread(target=self.ciclo, args=(msg,), daemon=True).start()

    def correr(self):
        threading.Thread(target=self.mqtt.correr, daemon=True).start()
        self.a_espera()
        self.publicar_estado("ESPERANDO")
        print(f"[E{self.a.estacion}] lista, esperando al carro (Ctrl+C para salir)", flush=True)
        try:
            while True:
                time.sleep(2)
                if self.mqtt.conectado.is_set() and not self.ocupada.locked():
                    self.publicar_estado("ESPERANDO")
        except KeyboardInterrupt:
            pass
        finally:
            self.publicar_estado("OFFLINE")
            self.mqtt.cerrar()


def main(argv=None, mc=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--broker", default="10.42.0.1")
    p.add_argument("--puerto", type=int, default=1883)
    p.add_argument("--estacion", type=int, default=1)
    p.add_argument("--pieza-dejo", default="A", help="pieza que queda en el carro (E1: A)")
    p.add_argument("--vel", type=int, default=60)
    p.add_argument("--vel-fino", type=int, default=25)
    p.add_argument("--vel-pinza", type=int, default=100)
    p.add_argument("--t-suelta", type=float, default=0.5)
    p.add_argument("--t-salida", type=float, default=3.0, help="s que espera tras el resultado antes de volver")
    p.add_argument("--tol-pos", type=float, default=0.04)
    p.add_argument("--tol-ang", type=float, default=6.0)
    p.add_argument("--sin-brazo", action="store_true")
    p.add_argument("--puerto-serie")
    a = p.parse_args(argv)

    datos = pp.cargar()
    faltan = [n for n in pp.POSES if n not in datos["poses"]]
    if faltan:
        sys.exit("faltan poses por enseñar: " + ", ".join(faltan))
    datos["pinza"]["vel"] = a.vel_pinza
    mc = mc or (BrazoFalso() if a.sin_brazo else pp.conectar(a.puerto_serie))
    b = pp.Brazo(mc, a.vel, a.vel_pinza)
    if not a.sin_brazo:
        input("Zona libre, cubo en el origen, paro a mano. Enter para llevar el brazo a la espera… ")
    Estacion(a, b, datos).correr()


if __name__ == "__main__":
    main()
