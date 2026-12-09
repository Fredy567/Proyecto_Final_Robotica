#!/usr/bin/env python3
"""Carrera simulada de punta a punta, sin hardware ni broker.

Junta el piloto del carrito (el mismo código que corre en el Pi5), las 4 estaciones con el
supervisor provisional, la estrategia del equipo y un brazo simulado, y un Race Control mínimo.
Los mensajes pasan por un bus en memoria que imita MQTT (comodines, retenidos, JSON).

El "mundo" mueve al carrito con errores que el carrito no conoce: la odometría cuenta de más la
distancia y de menos los giros, y hay una deriva lateral en las rectas. El carrito tiene que
corregirlos con el tag de cada dock y con las escalas.

    python sim/simulador_carrera.py                 # resumen en consola
    python sim/simulador_carrera.py --vision-real   # renderiza el tag y usa la visión de verdad
    python sim/simulador_carrera.py --evidencia out/  # escribe los CSV como en el Pi5
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
from collections import defaultdict
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "carrito" / "granprix_carrito"))
sys.path.insert(0, str(RAIZ / "estacion" / "src"))

from app_equipo.brazo_simulado import BrazoSimulado  # noqa: E402
from app_equipo.configuracion import cargar  # noqa: E402
from app_equipo.estrategia import Almacen, EstrategiaGranPrix  # noqa: E402
from granprix_carrito.nucleo import contrato  # noqa: E402
from granprix_carrito.nucleo.geometria import (  # noqa: E402
    DOCKS,
    Pose2D,
    dock_desde_global,
    envolver,
)
from granprix_carrito.nucleo.piloto import FIN, ConfigPiloto, Piloto  # noqa: E402
from supervisor_provisional.nucleo import (  # noqa: E402
    BrazoConFreno,
    ConfigSupervisor,
    SupervisorEstacion,
)

T0 = 1_770_000_000.0  # hora Unix base para los mensajes


# ------------------------------------------------------------------------ bus MQTT


def coincide(filtro: str, topico: str) -> bool:
    f, t = filtro.split("/"), topico.split("/")
    for i, parte in enumerate(f):
        if parte == "#":
            return True
        if i >= len(t) or (parte != "+" and parte != t[i]):
            return False
    return len(f) == len(t)


@dataclass
class BusMemoria:
    suscriptores: list[tuple[str, Callable[[str, dict[str, Any]], None]]] = field(
        default_factory=list
    )
    retenidos: dict[str, str] = field(default_factory=dict)
    cola: list[tuple[str, str]] = field(default_factory=list)
    registro: list[tuple[float, str, dict[str, Any]]] = field(default_factory=list)

    def suscribir(self, filtro: str, fn: Callable[[str, dict[str, Any]], None]) -> None:
        self.suscriptores.append((filtro, fn))
        for t, p in self.retenidos.items():
            if coincide(filtro, t):
                fn(t, json.loads(p))

    def publicar(self, t: float, topico: str, msg: dict[str, Any], retener: bool = False) -> None:
        carga = json.dumps(msg)  # obliga a que todo sea serializable, como en MQTT
        if retener:
            self.retenidos[topico] = carga
        self.cola.append((topico, carga))
        self.registro.append((t, topico, json.loads(carga)))

    def entregar(self) -> None:
        while self.cola:
            topico, carga = self.cola.pop(0)
            for filtro, fn in list(self.suscriptores):
                if coincide(filtro, topico):
                    fn(topico, json.loads(carga))


# ------------------------------------------------------------------------- mundo


@dataclass
class Mundo:
    """Carrito real. s_dist/s_giro: lo real ÷ lo que dice la odometría (lo que debe aprender)."""

    pose: Pose2D
    s_dist: float = 0.94
    s_giro: float = 1.05
    deriva: float = 0.03  # rad por metro recorrido que la odometría no ve
    ruido_odom: float = 0.002
    rng: random.Random = field(default_factory=lambda: random.Random(1))
    odom: Pose2D = field(default_factory=Pose2D)
    gyro_escala: float = 1.01  # error de escala del giróscopo
    gyro_sesgo: float = 0.002  # rad/s
    wz: float = 0.0  # lo que mide el giróscopo

    def mover(self, v: float, w: float, dt: float) -> None:
        d_odom = v * dt * (1 + self.rng.gauss(0, self.ruido_odom))
        a_odom = w * dt * (1 + self.rng.gauss(0, self.ruido_odom))
        # Lo real: escalas distintas y deriva.
        d = d_odom * self.s_dist
        a = a_odom * self.s_giro + self.deriva * abs(d)
        p = self.pose
        th = p.th + a / 2
        self.pose = Pose2D(p.x + d * math.cos(th), p.y + d * math.sin(th), envolver(p.th + a))
        self.wz = (a / dt) * self.gyro_escala + self.gyro_sesgo + self.rng.gauss(0, 0.003)
        o = self.odom
        tho = o.th + a_odom / 2
        self.odom = Pose2D(o.x + d_odom * math.cos(tho), o.y + d_odom * math.sin(tho),
                           envolver(o.th + a_odom))


class SensorTag:
    """Mide la pose en el dock si el tag está en el campo de visión de la cámara."""

    def __init__(self, rng: random.Random, vision_real: bool = False, fov_deg: float = 62.0):
        self.rng = rng
        self.fov = math.radians(fov_deg)
        self.vision = None
        if vision_real:
            from granprix_carrito.nucleo.vision_tag import (
                DetectorTags,
                MontajeDock,
                ParamsCamara,
                VisionDock,
            )

            self.camara = ParamsCamara.desde_fov(640, 480, 70)
            self.montaje = MontajeDock()
            self.vision = VisionDock(self.camara, self.montaje, DetectorTags())

    def medir(self, pose: Pose2D) -> list[tuple[int, Any]]:
        salida = []
        for n in DOCKS:
            p = dock_desde_global(n, pose)
            th = math.radians(p.dth)
            # Tag en (0.40, 0) del dock, cámara a 0.12 delante del centro.
            rx, ry = 0.40 - p.dx, 0.0 - p.dy
            f = math.cos(th) * rx + math.sin(th) * ry - 0.12
            lat = -math.sin(th) * rx + math.cos(th) * ry
            if not 0.12 < f < 0.9 or abs(math.atan2(lat, f)) > self.fov / 2 or abs(p.dth) > 35:
                continue
            if self.vision is not None:
                from granprix_carrito.nucleo.vision_tag import renderizar_escena

                img = renderizar_escena(n, p, self.montaje, self.camara)
                for m in self.vision.medir(img, {n}):
                    salida.append((n, m.pose))
            else:
                from granprix_carrito.nucleo.geometria import PoseDock

                ruido = 1 + 2 * max(0.0, f - 0.28)  # peor de lejos
                salida.append((n, PoseDock(p.dx + self.rng.gauss(0, 0.003 * ruido),
                                           p.dy + self.rng.gauss(0, 0.003 * ruido),
                                           p.dth + self.rng.gauss(0, 0.7 * ruido))))
        return salida


def lecturas_ruidosas(pose_global: Pose2D, rng: random.Random, t: float, ruido_giro: float = 3.0,
                      sesgo_borde: float = 0.4, cam_x: float = 0.125,
                      fov_deg: float = 52.0) -> list:
    """Lecturas como las del carro real: la posición del tag es buena y el giro, ruidoso y con
    un sesgo que crece hacia el borde de la imagen (distorsión de la lente)."""
    from granprix_carrito.nucleo.geometria import LecturaTag, PoseDock

    salida = []
    for n in DOCKS:
        p = dock_desde_global(n, pose_global)
        th = math.radians(p.dth)
        rx, ry = 0.40 - p.dx, -p.dy
        f = math.cos(th) * rx + math.sin(th) * ry + rng.gauss(0, 0.003)
        l_ = -math.sin(th) * rx + math.cos(th) * ry + rng.gauss(0, 0.003)
        rumbo = math.degrees(math.atan2(l_, f - cam_x))
        if not 0.12 < f - cam_x < 0.9 or abs(rumbo) > fov_deg / 2 - 2:
            continue
        dth = p.dth + rng.gauss(0, ruido_giro) + sesgo_borde * rumbo
        lect = LecturaTag(t, n, PoseDock(0, 0, 0), f, l_, rumbo)
        tx, ty = 0.40, 0.0
        thm = math.radians(dth)
        pose = PoseDock(tx - (math.cos(thm) * f - math.sin(thm) * l_),
                        ty - (math.sin(thm) * f + math.cos(thm) * l_), dth)
        salida.append(LecturaTag(t, n, pose, lect.f, lect.l, rumbo))
    return salida


class FuturoSim:
    def __init__(self, reloj: Callable[[], float], listo: float, resultado: Any = None,
                 error: BaseException | None = None):
        self._reloj, self._listo, self._r, self._e = reloj, listo, resultado, error

    def done(self) -> bool:
        return self._reloj() >= self._listo

    def result(self) -> Any:
        if self._e:
            raise self._e
        return self._r


class EjecutorSim:
    """Corre la estrategia al instante y entrega el resultado cuando pasa el tiempo del brazo."""

    def __init__(self, reloj: Callable[[], float], brazo: BrazoSimulado):
        self.reloj, self.brazo = reloj, brazo

    def submit(self, fn: Callable[..., Any], *args: Any) -> FuturoSim:
        antes = self.brazo.t_sim
        try:
            r, e = fn(*args), None
        except Exception as ex:  # noqa: BLE001
            r, e = None, ex
        return FuturoSim(self.reloj, self.reloj() + (self.brazo.t_sim - antes), r, e)


# ------------------------------------------------------------------------ carrera


@dataclass
class ResultadoSim:
    piloto: Piloto
    bus: BusMemoria
    mundo: Mundo
    t_final: float
    registros: dict[str, list[dict[str, Any]]]
    estaciones: dict[int, SupervisorEstacion]


def correr(
    equipo: int = 7,
    semilla: int = 1,
    vision_real: bool = False,
    t_max: float = 720.0,
    dt: float = 0.05,
    mundo: Mundo | None = None,
    eventos: Callable[[float, Piloto, Mundo], None] | None = None,
    piloto_cfg: dict[str, Any] | None = None,
    tmp: Path | None = None,
) -> ResultadoSim:
    import tempfile

    tmp = tmp or Path(tempfile.mkdtemp())
    reloj = {"t": 0.0}
    bus = BusMemoria()
    mundo = mundo or Mundo(DOCKS[1], rng=random.Random(semilla + 1))
    sensor = SensorTag(random.Random(semilla + 2), vision_real)

    # Estaciones.
    estaciones: dict[int, SupervisorEstacion] = {}
    for n in DOCKS:
        cfg = cargar(RAIZ / "estacion" / "config" / "estaciones.yaml", n)
        brazo = BrazoSimulado()
        freno = BrazoConFreno(brazo, cfg.caja_mm)
        alm = Almacen(tmp / f"alm{n}.json", len(cfg.almacen), len(cfg.recepcion))
        est = EstrategiaGranPrix(cfg, freno, alm, reloj=lambda b=brazo: b.t_sim,
                                 dormir=brazo._esperar)
        sup = SupervisorEstacion(ConfigSupervisor(n), est, freno,
                                 EjecutorSim(lambda: reloj["t"], brazo))
        estaciones[n] = sup
        for s in sup.suscripciones():
            bus.suscribir(s, lambda tp, m, sup=sup: sup.recibir(reloj["t"] + T0, tp, m))

    # Carrito.
    piloto = Piloto(ConfigPiloto(equipo=equipo, **(piloto_cfg or {})))
    registros: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for s in contrato.suscripciones(equipo):
        bus.suscribir(s, lambda tp, m: piloto.recibir_mqtt(reloj["t"] + T0, tp, m))

    # Race Control mínimo: tanda en carrera con este equipo y turno.
    bus.publicar(T0, contrato.t_estado_carrera(),
                 {"v": 1, "ts": T0, "tanda": "sim", "fase": "carrera", "equipos": [equipo]},
                 retener=True)
    bus.publicar(T0, contrato.t_turno(equipo), {"v": 1, "ts": T0, "autorizado": True},
                 retener=True)
    bus.entregar()

    t = 0.0
    t_tag = 0.0
    v = w = 0.0
    iniciado = False
    while t < t_max:
        t += dt
        reloj["t"] = t
        ts = T0 + t
        mundo.mover(v, w, dt)
        piloto.recibir_odom(ts, mundo.odom)
        piloto.recibir_imu(ts, mundo.wz)
        piloto.recibir_enlace(ts, True)
        piloto.recibir_bateria(7.9)
        if t - t_tag >= 1 / 15:
            t_tag = t
            for n, pose in sensor.medir(mundo.pose):
                piloto.recibir_tag(ts, n, pose)
        if not iniciado and t > 1.0:
            piloto.recibir_orden(ts, {"accion": "iniciar"})
            iniciado = True
        if eventos:
            eventos(t, piloto, mundo)
        out = piloto.paso(ts)
        v, w = out.v, out.w
        for topico, msg, _qos, ret in out.mqtt:
            bus.publicar(ts, topico, msg, ret)
        for nombre, fila in out.registros:
            registros[nombre].append(fila)
        for sup in estaciones.values():
            for topico, msg, _qos, ret in sup.paso(ts):
                bus.publicar(ts, topico, msg, ret)
        bus.entregar()
        if piloto.estado == FIN:
            # Lo que el piloto generó al recibir el último resultado sale en el paso siguiente.
            ultimo = piloto.paso(ts + dt)
            for topico, msg, _qos, ret in ultimo.mqtt:
                bus.publicar(ts + dt, topico, msg, ret)
            for nombre, fila in ultimo.registros:
                registros[nombre].append(fila)
            break
    return ResultadoSim(piloto, bus, mundo, t, registros, estaciones)


def resumen(r: ResultadoSim) -> str:
    p = r.piloto
    lineas = [f"estado final {p.estado} a los {r.t_final:.1f} s; intervenciones "
              f"{len(p.intervenciones)}"]
    for v in p.vueltas:
        lineas.append(f"  vuelta {v['vuelta']}: {v['tiempo']:.1f} s  sectores "
                      f"{v['s1']:.1f} {v['s2']:.1f} {v['s3']:.1f} {v['s4']:.1f}  "
                      f"{'válida' if v['valida'] else 'NO válida'}")
    for f in p.pits:
        lineas.append(
            f"  pit V{f['vuelta']} E{f['estacion']}: {f['tiempo_pit']:5.1f} s  "
            f"error {f['error_pos_antes'] * 100:4.1f} cm/{f['error_ang_antes']:4.1f}° → "
            f"{f['error_pos_despues'] * 100:4.1f} cm/{f['error_ang_despues']:4.1f}°  "
            f"reint {f['reintentos']}  cd {f['cd']:.3f} ca {f['ca']:.3f}  pieza {f['pieza'] or '-'}"
        )
    ca_real = 1 / r.mundo.gyro_escala if p.cfg.usar_imu else r.mundo.s_giro
    lineas.append(f"escalas aprendidas cd {p.escalas.cd:.3f} (real {r.mundo.s_dist}), "
                  f"ca {p.escalas.ca:.3f} (real {ca_real:.3f}); sesgo del giróscopo "
                  f"{p.sesgo_gyro:.4f} rad/s (real {r.mundo.gyro_sesgo})")
    return "\n".join(lineas)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--vision-real", action="store_true")
    ap.add_argument("--semilla", type=int, default=1)
    ap.add_argument("--evidencia", help="carpeta donde escribir los CSV")
    a = ap.parse_args()
    res = correr(semilla=a.semilla, vision_real=a.vision_real)
    print(resumen(res))
    if a.evidencia:
        from granprix_carrito.nucleo.evidencia import Evidencia

        ev = Evidencia(Path(a.evidencia), ["vueltas", "pits", "intervenciones", "mensajes"])
        for nombre, filas in res.registros.items():
            for fila in filas:
                ev.escribir(nombre, fila)
        for t, topico, msg in res.bus.registro:
            if not topico.endswith("/telemetria"):
                ev.escribir("mensajes", {"t": t, "direccion": "bus", "topico": topico,
                                         "contenido": msg})
        ev.cerrar()
        print(f"CSV en {a.evidencia}")
