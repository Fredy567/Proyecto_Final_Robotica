"""Pista local: broker MQTT + Race Control mínimo + 4 estaciones simuladas, sin internet.

Corre dentro del carro (contenedor ros2_dev) y solo usa la biblioteca estándar de Python
(las estaciones usan paho y yaml, que ya están).

    python3 herramientas/pista_local.py --equipo 4               # broker + RC + 4 estaciones
    python3 herramientas/pista_local.py --equipo 4 --sin-estaciones
    python3 herramientas/pista_local.py --equipo 4 --roja         # bandera roja (congela todo)

Si ya hay un broker en el puerto 1883 (Mosquitto), lo usa y no levanta el suyo.
Ctrl+C lo apaga todo.
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]


# --------------------------------------------------------------------------- broker MQTT 3.1.1

def coincide(filtro: str, topico: str) -> bool:
    f, t = filtro.split("/"), topico.split("/")
    for i, parte in enumerate(f):
        if parte == "#":
            return True
        if i >= len(t) or (parte != "+" and parte != t[i]):
            return False
    return len(f) == len(t)


def _cadena(datos: bytes, i: int) -> tuple[str, int]:
    n = struct.unpack_from("!H", datos, i)[0]
    return datos[i + 2:i + 2 + n].decode("utf-8", "replace"), i + 2 + n


def _bytes_cadena(s: str | bytes) -> bytes:
    b = s.encode() if isinstance(s, str) else s
    return struct.pack("!H", len(b)) + b


def _paquete(tipo_flags: int, cuerpo: bytes) -> bytes:
    n, largo = len(cuerpo), bytearray()
    while True:
        d, n = n % 128, n // 128
        largo.append(d | (0x80 if n else 0))
        if not n:
            break
    return bytes([tipo_flags]) + bytes(largo) + cuerpo


class Cliente:
    def __init__(self, broker: "Broker", sock: socket.socket, dir_: tuple) -> None:
        self.broker, self.sock, self.dir = broker, sock, dir_
        self.id = "?"
        self.subs: dict[str, int] = {}
        self.will: tuple[str, bytes, int, bool] | None = None
        self.keepalive = 0
        self.ultimo = time.time()
        self.envio = threading.Lock()
        self.pid = 0
        self.vivo = True

    def enviar(self, datos: bytes) -> None:
        try:
            with self.envio:
                self.sock.sendall(datos)
        except OSError:
            self.cerrar(limpio=False)

    def publicar(self, topico: str, carga: bytes, qos: int, retener: bool) -> None:
        cuerpo = _bytes_cadena(topico)
        if qos:
            self.pid = self.pid % 65535 + 1
            cuerpo += struct.pack("!H", self.pid)
        self.enviar(_paquete(0x30 | (qos << 1) | int(retener), cuerpo + carga))

    def cerrar(self, limpio: bool) -> None:
        if not self.vivo:
            return
        self.vivo = False
        try:
            self.sock.close()
        except OSError:
            pass
        self.broker.quitar(self)
        if not limpio and self.will:
            t, c, q, r = self.will
            self.broker.distribuir(t, c, q, r)

    def _leer(self, n: int) -> bytes:
        datos = b""
        while len(datos) < n:
            parte = self.sock.recv(n - len(datos))
            if not parte:
                raise ConnectionError
            datos += parte
        return datos

    def atender(self) -> None:
        try:
            while self.vivo:
                cab = self._leer(1)[0]
                mult, largo = 1, 0
                while True:
                    d = self._leer(1)[0]
                    largo += (d & 127) * mult
                    mult *= 128
                    if not d & 128:
                        break
                cuerpo = self._leer(largo) if largo else b""
                self.ultimo = time.time()
                if self._paquete(cab >> 4, cab & 15, cuerpo):
                    self.cerrar(limpio=True)
                    return
        except (OSError, ConnectionError, struct.error, IndexError):
            self.cerrar(limpio=False)

    def _paquete(self, tipo: int, flags: int, d: bytes) -> bool:
        if tipo == 1:  # CONNECT
            _, i = _cadena(d, 0)
            i += 1
            banderas = d[i]
            self.keepalive = struct.unpack_from("!H", d, i + 1)[0]
            i += 3
            self.id, i = _cadena(d, i)
            if banderas & 0x04:
                wt, i = _cadena(d, i)
                n = struct.unpack_from("!H", d, i)[0]
                wc = d[i + 2:i + 2 + n]
                self.will = (wt, wc, (banderas >> 3) & 3, bool(banderas & 0x20))
            self.broker.registrar(self)
            self.enviar(_paquete(0x20, b"\x00\x00"))
        elif tipo == 3:  # PUBLISH
            qos, retener = (flags >> 1) & 3, bool(flags & 1)
            topico, i = _cadena(d, 0)
            if qos:
                pid = d[i:i + 2]
                i += 2
                self.enviar(_paquete(0x40 if qos == 1 else 0x50, pid))
            self.broker.distribuir(topico, d[i:], min(qos, 1), retener)
        elif tipo == 6:  # PUBREL (QoS 2)
            self.enviar(_paquete(0x70, d[:2]))
        elif tipo == 8:  # SUBSCRIBE
            pid, i, nuevos, codigos = d[:2], 2, [], bytearray()
            while i < len(d):
                filtro, i = _cadena(d, i)
                qos = min(d[i], 1)
                i += 1
                self.subs[filtro] = qos
                nuevos.append(filtro)
                codigos.append(qos)
            self.enviar(_paquete(0x90, pid + bytes(codigos)))
            for t, (c, q) in list(self.broker.retenidos.items()):
                for f in nuevos:
                    if coincide(f, t):
                        self.publicar(t, c, min(q, self.subs[f]), True)
                        break
        elif tipo == 10:  # UNSUBSCRIBE
            i = 2
            while i < len(d):
                filtro, i = _cadena(d, i)
                self.subs.pop(filtro, None)
            self.enviar(_paquete(0xB0, d[:2]))
        elif tipo == 12:  # PINGREQ
            self.enviar(_paquete(0xD0, b""))
        elif tipo == 14:  # DISCONNECT
            return True
        return False


class Broker:
    def __init__(self, puerto: int = 1883) -> None:
        self.clientes: dict[str, Cliente] = {}
        self.retenidos: dict[str, tuple[bytes, int]] = {}
        self.cerrojo = threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("0.0.0.0", puerto))
        self.srv.listen(32)

    def registrar(self, c: Cliente) -> None:
        with self.cerrojo:
            viejo = self.clientes.get(c.id)
            self.clientes[c.id] = c
        if viejo and viejo is not c:
            print(f"[broker] OJO: {c.id} conectado dos veces (hay una copia vieja corriendo)",
                  flush=True)
            viejo.will = None
            viejo.cerrar(limpio=True)
        print(f"[broker] conectado {c.id} desde {c.dir[0]}", flush=True)

    def quitar(self, c: Cliente) -> None:
        with self.cerrojo:
            if self.clientes.get(c.id) is c:
                del self.clientes[c.id]
                print(f"[broker] desconectado {c.id}", flush=True)

    def distribuir(self, topico: str, carga: bytes, qos: int, retener: bool) -> None:
        if retener:
            with self.cerrojo:
                if carga:
                    self.retenidos[topico] = (carga, qos)
                else:
                    self.retenidos.pop(topico, None)
        with self.cerrojo:
            destinos = list(self.clientes.values())
        for c in destinos:
            for f, q in list(c.subs.items()):
                if coincide(f, topico):
                    c.publicar(topico, carga, min(q, qos), False)
                    break

    def vigilar(self) -> None:
        while True:
            time.sleep(0.5)
            ahora = time.time()
            with self.cerrojo:
                lista = list(self.clientes.values())
            for c in lista:
                if c.keepalive and ahora - c.ultimo > 1.5 * c.keepalive + 0.5:
                    print(f"[broker] {c.id} sin latido: lo desconecto", flush=True)
                    c.cerrar(limpio=False)

    def correr(self) -> None:
        threading.Thread(target=self.vigilar, daemon=True).start()
        while True:
            s, d = self.srv.accept()
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            threading.Thread(target=Cliente(self, s, d).atender, daemon=True).start()


# --------------------------------------------------------------------------- Race Control

def race_control(broker: Broker | None, puerto: int, equipo: int, roja: bool,
                 avisar: bool = True) -> None:
    ts = time.time()
    mensajes = [
        ("granprix/carrera/estado",
         {"v": 1, "ts": ts, "tanda": "local", "fase": "roja" if roja else "carrera",
          "equipos": [equipo]}),
        ("granprix/carrera/bandera", {"v": 1, "ts": ts, "bandera": "roja" if roja else "verde"}),
        (f"granprix/eq{equipo:02d}/turno", {"v": 1, "ts": ts, "autorizado": True}),
    ] + [(f"granprix/estacion/{n}/turno", {"v": 1, "ts": ts, "equipo": equipo})
         for n in (1, 2, 3, 4)]
    for topico, msg in mensajes:
        carga = json.dumps(msg).encode()
        if broker:
            broker.distribuir(topico, carga, 1, True)
        else:  # Mosquitto: publicar como cliente con un socket simple
            s = socket.create_connection(("127.0.0.1", puerto), timeout=3)
            s.sendall(_paquete(0x10, _bytes_cadena("MQTT") + b"\x04\x02\x00\x3c"
                               + _bytes_cadena("race_control")))
            s.recv(4)
            s.sendall(_paquete(0x31, _bytes_cadena(topico) + carga))
            s.sendall(_paquete(0xE0, b""))
            s.close()
    if avisar:
        print(f"[race control] tanda local · fase {'ROJA' if roja else 'carrera'} · "
              f"turno para eq{equipo:02d} (se repite cada 2 s)", flush=True)


# --------------------------------------------------------------------------- main

def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--equipo", type=int, default=4)
    p.add_argument("--puerto", type=int, default=1883)
    p.add_argument("--sin-estaciones", action="store_true")
    p.add_argument("--roja", action="store_true")
    p.add_argument("--reales", type=int, nargs="*", default=[],
                   help="estaciones atendidas por un brazo real (no se simulan), p. ej. --reales 1")
    a = p.parse_args()

    import signal

    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    # Copias viejas de las estaciones (de una pista anterior) se pelean el nombre en el broker.
    subprocess.run(["pkill", "-f", "supervisor_provisional"], check=False)
    time.sleep(1.0)

    broker = None
    try:
        broker = Broker(a.puerto)
        threading.Thread(target=broker.correr, daemon=True).start()
        print(f"[broker] escuchando en 0.0.0.0:{a.puerto}", flush=True)
    except OSError:
        print(f"[broker] el puerto {a.puerto} ya está ocupado: uso el broker que ya corre",
              flush=True)
    time.sleep(0.3)
    race_control(broker, a.puerto, a.equipo, a.roja)

    procesos = []
    if not a.sin_estaciones:
        entorno = dict(os.environ, PYTHONPATH=str(RAIZ / "estacion" / "src"))
        for n in (m for m in (1, 2, 3, 4) if m not in a.reales):
            procesos.append(subprocess.Popen(
                [sys.executable, "-m", "supervisor_provisional", "--estacion", str(n),
                 "--simulado", "--broker", "127.0.0.1", "--puerto", str(a.puerto),
                 "--equipo", str(a.equipo), "--reiniciar-almacen"],
                env=entorno, cwd=str(RAIZ)))
        sim = [f"E{m}" for m in (1, 2, 3, 4) if m not in a.reales]
        print(f"[estaciones] {', '.join(sim)} simuladas arrancando"
              + (f" · E{', E'.join(map(str, a.reales))} real(es)" if a.reales else ""), flush=True)
    print("Listo. Ctrl+C para apagar.", flush=True)
    try:
        n_vuelta = 0
        while True:
            time.sleep(1)
            n_vuelta += 1
            if n_vuelta % 2 == 0:
                try:
                    race_control(broker, a.puerto, a.equipo, a.roja, avisar=False)
                except OSError:
                    print("[race control] no llego al broker", flush=True)
            for i, pr in enumerate(procesos):
                if pr.poll() is not None:
                    print(f"[estaciones] E{i + 1} se cayó (código {pr.returncode})", flush=True)
                    procesos[i] = subprocess.Popen(pr.args, env=entorno, cwd=str(RAIZ))
    except KeyboardInterrupt:
        pass
    finally:
        for pr in procesos:
            pr.terminate()
        print("apagado", flush=True)


if __name__ == "__main__":
    main()
