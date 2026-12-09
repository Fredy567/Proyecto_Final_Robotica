"""Arranca el supervisor provisional con la estrategia del equipo.

    python -m supervisor_provisional --estacion 2 --broker 192.168.50.10
    python -m supervisor_provisional --estacion 2 --simulado          # sin brazo
    python -m supervisor_provisional --estacion 2 --equipo 7          # turno fijo para pruebas

La estación sale de --estacion, de GRANPRIX_ESTACION o de la IP (.21 → 1 … .24 → 4).
La clave del broker va en GRANPRIX_MQTT_CLAVE, nunca como argumento.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from app_equipo.configuracion import cargar
from app_equipo.estrategia import Almacen, EstrategiaGranPrix

from .nucleo import BrazoConFreno, ConfigSupervisor, SupervisorEstacion

log = logging.getLogger("supervisor")
RAIZ = Path(__file__).resolve().parents[2]


def estacion_por_ip() -> int | None:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.50.10", 1883))
        ultimo = int(s.getsockname()[0].split(".")[-1])
        s.close()
    except OSError:
        return None
    return ultimo - 20 if 21 <= ultimo <= 24 else None


def crear_cliente_mqtt(identificador: str):  # type: ignore[no-untyped-def]
    import paho.mqtt.client as mqtt

    try:  # paho-mqtt 2.x
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=identificador)
    except AttributeError:  # paho-mqtt 1.x
        return mqtt.Client(client_id=identificador)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--estacion", type=int,
                   default=int(os.environ["GRANPRIX_ESTACION"]) if "GRANPRIX_ESTACION" in os.environ
                   else None)
    p.add_argument("--broker", default=os.environ.get("GRANPRIX_BROKER", "192.168.50.10"))
    p.add_argument("--puerto", type=int, default=1883)
    p.add_argument("--usuario", default=None, help="por defecto estacionN")
    p.add_argument("--config", default=str(RAIZ / "config" / "estaciones.yaml"))
    p.add_argument("--simulado", action="store_true", help="brazo simulado (sin hardware)")
    p.add_argument("--puerto-serie", default=os.environ.get("JETCOBOT_PUERTO", "/dev/ttyUSB0"))
    p.add_argument("--baudios", type=int, default=1_000_000)
    p.add_argument("--equipo", type=int, default=None, help="turno fijo si nadie lo asigna")
    p.add_argument("--t-max-cambio", type=float, default=25.0)
    p.add_argument("--estado-almacen", default=None)
    p.add_argument("--reiniciar-almacen", action="store_true")
    args = p.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")

    n = args.estacion or estacion_por_ip()
    if n not in (1, 2, 3, 4):
        raise SystemExit("no sé qué estación soy: usa --estacion N o GRANPRIX_ESTACION")
    cfg_est = cargar(Path(args.config), n)

    if args.simulado:
        from app_equipo.brazo_simulado import BrazoSimulado

        brazo = BrazoSimulado(dormir=True)
    else:
        from app_equipo.brazo_jetcobot import BrazoJetCobot

        brazo = BrazoJetCobot(args.puerto_serie, args.baudios)
    freno = BrazoConFreno(brazo, cfg_est.caja_mm)
    almacen = Almacen(
        Path(args.estado_almacen or Path.home() / ".granprix" / f"almacen_e{n}.json"),
        len(cfg_est.almacen), len(cfg_est.recepcion),
    )
    if args.reiniciar_almacen:
        almacen.reiniciar()
    estrategia = EstrategiaGranPrix(cfg_est, freno, almacen)
    sup = SupervisorEstacion(
        ConfigSupervisor(n, t_max_cambio=args.t_max_cambio, equipo_por_defecto=args.equipo),
        estrategia, freno, ThreadPoolExecutor(max_workers=1),
    )

    cliente = crear_cliente_mqtt(f"estacion{n}")
    cliente.username_pw_set(args.usuario or f"estacion{n}", os.environ.get("GRANPRIX_MQTT_CLAVE"))
    topico_lw, msg_lw = sup.ultima_voluntad()
    cliente.will_set(topico_lw, json.dumps(msg_lw), qos=1, retain=True)
    cerrojo = threading.Lock()
    conectado = threading.Event()

    def al_conectar(c, _u, _f, rc):  # type: ignore[no-untyped-def]
        if rc == 0:
            for s in sup.suscripciones():
                c.subscribe(s, qos=1)
            conectado.set()
            log.info("conectado al broker %s como estación %d (%s)", args.broker, n, cfg_est.rol)
        else:
            log.error("el broker rechazó la conexión (rc=%s)", rc)

    def al_desconectar(_c, _u, rc):  # type: ignore[no-untyped-def]
        conectado.clear()
        log.warning("sin broker (rc=%s)", rc)

    def al_mensaje(_c, _u, m):  # type: ignore[no-untyped-def]
        try:
            msg = json.loads(m.payload.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            return
        if isinstance(msg, dict):
            with cerrojo:
                sup.recibir(time.time(), m.topic, msg)

    cliente.on_connect = al_conectar
    cliente.on_disconnect = al_desconectar
    cliente.on_message = al_mensaje
    cliente.reconnect_delay_set(1, 5)
    cliente.connect_async(args.broker, args.puerto, keepalive=2)
    cliente.loop_start()

    parar = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: parar.set())
    signal.signal(signal.SIGINT, lambda *_: parar.set())
    t_sin_broker = time.time()
    try:
        while not parar.is_set():
            ahora = time.time()
            if conectado.is_set():
                t_sin_broker = ahora
            elif ahora - t_sin_broker > 3.0 and not freno.congelado:
                log.error("más de 3 s sin broker: congelo el brazo")
                freno.congelar()
            with cerrojo:
                salidas = sup.paso(ahora)
            for topico, msg, qos, retain in salidas:
                cliente.publish(topico, json.dumps(msg), qos=qos, retain=retain)
            time.sleep(0.05)
    finally:
        cliente.publish(topico_lw, json.dumps({**msg_lw, "ts": time.time()}), qos=1, retain=True)
        cliente.loop_stop()
        cliente.disconnect()


if __name__ == "__main__":
    main()
