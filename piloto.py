"""Piloto del carrito: máquina de estados de la carrera, ejecutor de tramos y pit.

No importa ROS ni MQTT. El nodo ROS (o el simulador) le pasa lo que llega y llama a `paso(t)`
a 20 Hz; `paso` devuelve la velocidad a mandar y lo que hay que publicar o guardar.

Estados: ESPERA → CUENTA → (ACOPLANDO → ESPERANDO → INTERCAMBIO → SALIENDO → NAVEGANDO)×n → FIN.
FALLA espera a un humano (Reset desde el tablero). Las pausas (E-stop, bandera roja, sin
enlace con el broker, sin turno) no son estados: congelan el movimiento y los temporizadores.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field
from typing import Any

from . import contrato
from .calibracion import EstimadorEscalas
from .geometria import (
    DOCKS,
    Avance,
    Giro,
    LecturaTag,
    Pose2D,
    PoseDock,
    Primitiva,
    dock_desde_global,
    envolver,
    global_desde_dock,
    plan_acople,
    plan_tramo,
    siguiente_dock,
)

ESPERA = "ESPERA"
CUENTA = "CUENTA"
NAVEGANDO = "NAVEGANDO"
ACOPLANDO = "ACOPLANDO"
ESPERANDO = "ESPERANDO"
INTERCAMBIO = "INTERCAMBIO"
SALIENDO = "SALIENDO"
FALLA = "FALLA"
FIN = "FIN"

FASES_CON_TURNO = ("calentamiento", "carrera")


@dataclass
class ConfigPiloto:
    equipo: int = 1
    vueltas: int = 4
    dock_inicial: int = 1
    # Velocidades (reglamento: máx 0,20 m/s y 0,8 rad/s).
    v_max: float = 0.12
    v_min: float = 0.03
    w_max: float = 0.6
    w_min: float = 0.18
    acel: float = 0.3
    acel_ang: float = 1.5
    k_v: float = 1.2
    k_w: float = 2.0
    k_rumbo: float = 1.5  # sostiene el rumbo de la odometría en las rectas
    tol_avance: float = 0.005
    tol_giro: float = math.radians(1.0)
    # Acople (reglamento: ≤ 4 cm y ≤ 6°). Se apunta un poco más fino para tener margen.
    tol_pos: float = 0.03
    tol_ang: float = 4.5
    tol_lateral: float = 0.022  # con más error lateral se retrocede y se vuelve a entrar
    retroceso: float = 0.18
    # El tramo termina `predock` antes de la cruz: desde ahí el tag se ve bien y la entrada
    # final (girar, avanzar, girar) se planea con la pose medida. No cuenta como reintento.
    predock: float = 0.25
    max_reintentos: int = 2
    # Medición con el tag.
    n_muestras: int = 5
    t_asentar: float = 0.25  # espera tras frenar antes de medir
    t_medir: float = 1.5
    t_sin_tag: float = 2.5
    # Si al frenar no ve el tag, gira buscándolo antes de gastar un reintento (grados,
    # respecto al rumbo con el que frenó). Gratis: no cuenta como reintento.
    barrido_deg: tuple[float, ...] = (25.0, -25.0, 50.0, -50.0, 75.0, -75.0)
    # Primera parada de la carrera (E1, desde la salida): NO se mueve. Espera quieto a ver el tag
    # (la cámara puede tardar); si pasan t_espera_inicial s sin verlo, pasa a FALLA.
    t_espera_inicial: float = 90.0
    # Tolerancia más estricta SOLO para la salida de E1: un rumbo torcido ahí se vuelve diagonal en el tramo.
    tol_pos_inicial: float = 0.025
    tol_ang_inicial: float = 3.0
    # El giro que da el tag es ruidoso (la posición no): se fija una vez con muchas muestras
    # y con el tag centrado, y después lo lleva el rumbo del carro con una corrección suave.
    n_rumbo: int = 15
    max_centrar: float = 6.0
    # Rumbo (grados) al que se ve el tag desde la cámara cuando el carro está bien alineado con
    # el dock. Si la cámara mira un poco a un lado (yaw_camara_deg), no es 0: es -yaw_camara_deg.
    rumbo_ref: float = 0.0
    k_fusion: float = 0.5
    # Estación.
    t_respuesta: float = 20.0
    t_espera_estacion: float = 6.0  # si la estación no se pone en ESPERANDO, se manda igual
    # Otros.
    t_cuenta: float = 3.0
    t_enlace: float = 1.5
    periodo_telemetria: float = 0.2
    usar_odom: bool = True
    t_odom_viejo: float = 0.5
    # Rumbo de la IMU (giróscopo) para girar y sostener las rectas: ve lo que las ruedas no.
    usar_imu: bool = True
    t_imu_viejo: float = 0.5
    # Dónde está el centro de la cruz visto desde el carro cuando está en el punto donde SÍ ve
    # el tag, por dock E1..E4: [adelante_cm, izquierda_cm, grados] × 4 (12 números). Con ceros
    # el carro cree que ese punto es la cruz (comportamiento anterior).
    offset_cruz: list = field(default_factory=lambda: [0.0] * 12)


@dataclass
class Salidas:
    v: float = 0.0
    w: float = 0.0
    mqtt: list[tuple[str, dict[str, Any], int, bool]] = field(default_factory=list)
    registros: list[tuple[str, dict[str, Any]]] = field(default_factory=list)
    ros: list[tuple[str, dict[str, Any]]] = field(default_factory=list)
    log: list[str] = field(default_factory=list)


# ----------------------------------------------------------------------------- ejecutor


class Ejecutor:
    """Ejecuta giros y avances contra la odometría, corregidos con las escalas.

    Pide a la odometría `ángulo / ca` y `distancia / cd`. La distancia sale de las ruedas
    (cada incremento proyectado sobre el rumbo de la propia odometría) y el ángulo del rumbo de
    control (IMU si hay). Cuenta lo medido en el tramo para el estimador de escalas.
    """

    def __init__(self, cfg: ConfigPiloto):
        self.cfg = cfg
        self.cola: list[Primitiva] = []
        self.cd = 1.0
        self.ca = 1.0
        self.v = 0.0
        self.w = 0.0
        self._actual: Primitiva | None = None
        self._th0 = 0.0
        self._th_prev = 0.0
        self._giro_acum = 0.0
        self._avance = 0.0
        self._odom_prev = Pose2D()
        self._t_prim = 0.0
        self._limite = 0.0
        # Contadores del tramo.
        self.dist_odom = 0.0
        self.giro_odom = 0.0
        self.avisos: list[str] = []

    @property
    def activo(self) -> bool:
        return self._actual is not None or bool(self.cola)

    def reiniciar_contadores(self) -> None:
        self.dist_odom = 0.0
        self.giro_odom = 0.0

    def cargar(self, plan: list[Primitiva], cd: float, ca: float) -> None:
        self.cola = list(plan)
        self.cd, self.ca = cd, ca
        self._actual = None

    def cancelar(self) -> None:
        self.cola = []
        self._actual = None
        self.v = self.w = 0.0

    def _empezar(self, odom: Pose2D, yaw: float) -> None:
        self._actual = self.cola.pop(0)
        self._th0 = yaw
        self._th_prev = yaw
        self._odom_prev = odom
        self._giro_acum = 0.0
        self._avance = 0.0
        self._t_prim = 0.0
        c = self.cfg
        if isinstance(self._actual, Giro):
            self._limite = abs(self._actual.angulo / self.ca) / c.w_min + 3.0
        else:
            self._limite = abs(self._actual.distancia / self.cd) / c.v_min + 3.0

    def _rampa(self, previo: float, objetivo: float, acel: float, dt: float) -> float:
        return max(previo - acel * dt, min(previo + acel * dt, objetivo))

    def paso(self, odom: Pose2D, yaw: float, dt: float) -> tuple[float, float]:
        """`odom`: pose de las ruedas; `yaw`: rumbo de control (IMU, o el de las ruedas)."""
        c = self.cfg
        if self._actual is None:
            if not self.cola:
                self.v = self.w = 0.0
                return 0.0, 0.0
            self._empezar(odom, yaw)
        d = envolver(yaw - self._th_prev)
        self._th_prev = yaw
        self._giro_acum += d
        self.giro_odom += d
        o = self._odom_prev
        self._avance += (odom.x - o.x) * math.cos(odom.th) + (odom.y - o.y) * math.sin(odom.th)
        self._odom_prev = odom
        self._t_prim += dt
        prim = self._actual
        assert prim is not None
        terminado = False
        if isinstance(prim, Giro):
            objetivo = prim.angulo / self.ca
            resto = objetivo - self._giro_acum
            if abs(resto) <= c.tol_giro or resto * objetivo < 0:
                terminado = True
            else:
                mag = max(c.w_min, min(c.w_max, c.k_w * abs(resto)))
                self.w = self._rampa(self.w, math.copysign(mag, resto), c.acel_ang, dt)
                self.v = self._rampa(self.v, 0.0, c.acel, dt)
        else:
            objetivo = prim.distancia / self.cd
            avance = self._avance
            resto = objetivo - avance
            if abs(resto) <= c.tol_avance or resto * objetivo < 0:
                terminado = True
                self.dist_odom += abs(avance)
            else:
                mag = max(c.v_min, min(c.v_max, c.k_v * abs(resto)))
                self.v = self._rampa(self.v, math.copysign(mag, resto), c.acel, dt)
                error_rumbo = envolver(self._th0 - yaw)
                self.w = max(-0.3, min(0.3, c.k_rumbo * error_rumbo))
        if not terminado and self._t_prim > self._limite:
            self.avisos.append(f"primitiva {prim} sin terminar en {self._limite:.1f} s")
            terminado = True
            if isinstance(prim, Avance):
                self.dist_odom += abs(self._avance)
        if terminado:
            self._actual = None
            self.v = self.w = 0.0
            if not self.cola:
                return 0.0, 0.0
        return self.v, self.w


# ------------------------------------------------------------------------------ piloto


@dataclass
class Parada:
    dock: int
    llegada: float
    reintentos: int = 0
    antes: PoseDock | None = None
    despues: PoseDock | None = None
    t_solicitud: float = 0.0
    muestras: list[PoseDock] = field(default_factory=list)
    midiendo: bool = True
    t_fase: float = 0.0  # t_activo al entrar a la subfase
    pieza_antes: str | None = None
    motivo_falla: str = ""
    t_desde: float = 0.0  # hora desde la que se aceptan muestras del tag
    llegada_dx: float = 0.0  # dónde debía frenar al llegar (−predock si viene de un tramo)
    aproximado: bool = False  # ya hizo la entrada final (gratis); lo que sigue son reintentos
    enviada: bool = False  # la solicitud ya salió
    t_freno: float = 0.0  # último frenado antes de pedir el pit
    barrido: int = 0  # cuántos giros de búsqueda lleva sin ver el tag
    centrados: int = 0  # giros para poner el tag al centro de la imagen
    t_aviso: float = 0.0  # último aviso de «reposicione» en la salida
    acercamientos: int = 0  # avances gratis cuando frenó lejos y no ve el tag
    th0: float | None = None  # giro en el dock (grados) cuando el rumbo de control valía r0
    r0: float = 0.0
    al_centro: bool = False  # ya vio el tag y está yendo (por odometría) al centro de la cruz
    autonomo: bool = False  # tras un Reset del tablero: se acomoda SOLO (busca el tag y corrige)


@dataclass
class VueltaEnCurso:
    numero: int
    t_inicio: float
    t_ultimo: float
    sectores: dict[int, float] = field(default_factory=dict)
    estaciones: list[int] = field(default_factory=list)
    intervenciones: int = 0


class Piloto:
    def __init__(self, cfg: ConfigPiloto, escalas: EstimadorEscalas | None = None):
        self.cfg = cfg
        self.escalas = escalas or EstimadorEscalas()
        self.ejecutor = Ejecutor(cfg)
        self.estado = ESPERA
        self.t = 0.0
        self.t_activo = 0.0
        self._t_prev: float | None = None
        # Entradas.
        self.odom = Pose2D()
        self._t_odom_real = -1e9
        self.yaw_imu = 0.0
        self._t_imu = -1e9
        self.sesgo_gyro = 0.0
        self._t_quieto = -1e9  # desde cuándo el mando es cero
        self.t_enlace = -1e9
        self.enlace_ok = False
        self.fase = "pendiente"
        self.autorizado = False
        self.bandera_rc = "verde"
        self.estop = False
        self.bateria: float | None = None
        self.estaciones: dict[int, str] = {n: "?" for n in DOCKS}
        self._tags: list[LecturaTag] = []
        self.ultimo_tag: dict[str, Any] | None = None
        # Pose: map → odom, que se corrige con cada medición (REP-105).
        self.map_odom = Pose2D()
        self._fijar_pose_global(self._marco_tag(cfg.dock_inicial))
        # Carrera.
        self.corriendo = False
        self.t_inicio = 0.0
        self.t_cuenta = 0.0
        self.pieza: str | None = None
        self.dock_objetivo = cfg.dock_inicial
        self.parada: Parada | None = None
        self.vuelta: VueltaEnCurso | None = None
        self.vueltas: list[dict[str, Any]] = []
        self.pits: list[dict[str, Any]] = []
        self.intervenciones: list[dict[str, Any]] = []
        self.info_estacion: dict[int, dict[str, Any]] = {n: {} for n in DOCKS}
        self._tramo_inicio: Pose2D | None = None
        self.motivo_falla = ""
        self._t_telemetria = -1e9
        self._out = Salidas()
        self._v_cmd = 0.0
        self._w_cmd = 0.0

    # ------------------------------------------------------------------ pose

    @property
    def pose(self) -> Pose2D:
        return self.map_odom.componer(self.odom)

    def _hay_offset(self, dock: int) -> bool:
        o = (list(self.cfg.offset_cruz) + [0.0] * 12)[3 * (dock - 1): 3 * dock]
        return any(abs(x) > 1e-9 for x in o)

    def _marco_tag(self, dock: int) -> Pose2D:
        """Marco donde el carro ve el tag: la cruz del dock corrida lo que midió el equipo."""
        o = list(self.cfg.offset_cruz) + [0.0] * 12
        i = 3 * (dock - 1)
        cruz_desde_carro = Pose2D(o[i] / 100.0, o[i + 1] / 100.0, math.radians(o[i + 2]))
        return DOCKS[dock].componer(cruz_desde_carro.inversa())

    def _fijar_pose_global(self, pose: Pose2D) -> None:
        self.map_odom = pose.componer(self.odom.inversa())

    # --------------------------------------------------------------- entradas

    def recibir_odom(self, t: float, pose: Pose2D) -> None:
        if not self.cfg.usar_odom:
            return
        self.odom = pose
        self._t_odom_real = t

    def recibir_imu(self, t: float, wz: float) -> None:
        """Velocidad angular z del giróscopo (rad/s), integrada para el rumbo de control."""
        if not self.cfg.usar_imu:
            return
        # Con el carrito quieto (mando cero hace más de 0,7 s) se estima el sesgo del giróscopo.
        if self._v_cmd == 0.0 and self._w_cmd == 0.0 and t - self._t_quieto > 0.7:
            self.sesgo_gyro += 0.02 * (wz - self.sesgo_gyro)
        if t - self._t_imu < 0.2:
            self.yaw_imu = envolver(self.yaw_imu + (wz - self.sesgo_gyro) * (t - self._t_imu))
        self._t_imu = t

    def _rumbo_control(self) -> float:
        """Rumbo de la IMU si está al día; si no, el de la odometría."""
        if self.cfg.usar_imu and self.t - self._t_imu < self.cfg.t_imu_viejo:
            return self.yaw_imu
        return self.odom.th

    def recibir_tag(self, t: float, tag_id: int, pose: PoseDock, distancia: float = 0.0,
                    f: float | None = None, l: float | None = None,  # noqa: E741
                    rumbo_cam: float | None = None) -> None:
        if f is None or l is None:
            # Sin f/l (simulador): el tag está a tag_x delante de la cruz, en el eje.
            th = math.radians(pose.dth)
            rx, ry = 0.40 - pose.dx, -pose.dy
            f = math.cos(th) * rx + math.sin(th) * ry
            l = -math.sin(th) * rx + math.cos(th) * ry  # noqa: E741
        if rumbo_cam is None:
            rumbo_cam = math.degrees(math.atan2(l, max(f, 1e-3)))
        self._tags.append(LecturaTag(t, tag_id, pose, f, l, rumbo_cam))
        self._tags = [x for x in self._tags if t - x.t < 3.0]
        self.ultimo_tag = {
            "t": t, "id": tag_id, "dx": pose.dx, "dy": pose.dy, "dth": pose.dth,
            "distancia": distancia,
        }

    def recibir_enlace(self, t: float, ok: bool) -> None:
        self.enlace_ok = ok
        if ok:
            self.t_enlace = t

    def recibir_bateria(self, voltios: float) -> None:
        self.bateria = voltios

    def recibir_mqtt(self, t: float, topico: str, msg: dict[str, Any]) -> None:
        eq = self.cfg.equipo
        if topico == contrato.t_estado_carrera():
            self.fase = str(msg.get("fase", self.fase))
            equipos = msg.get("equipos")
            if isinstance(equipos, list) and eq not in equipos and self.fase != "fin":
                self.autorizado = False
            if self.fase == "roja":
                self.bandera_rc = "roja"
        elif topico == contrato.t_bandera():
            self.bandera_rc = str(msg.get("bandera", "verde"))
        elif topico == contrato.t_turno(eq):
            self.autorizado = bool(msg.get("autorizado", False))
        elif (est := contrato.estacion_de_topico(topico)) is not None:
            n, canal = est
            if canal == "estado":
                self.estaciones[n] = str(msg.get("estado", "?"))
                self._estado_estacion(n)
            elif canal == "resultado" and msg.get("equipo") == eq:
                self._resultado_estacion(t, n, msg)

    def recibir_orden(self, t: float, orden: dict[str, Any]) -> None:
        accion = orden.get("accion")
        if accion == "iniciar":
            self._ordenar_iniciar(t)
        elif accion == "estop":
            self._intervencion(t, "web", "E-stop del equipo")
            self.estop = True
            self.ejecutor.cancelar()
        elif accion == "reset":
            dock = orden.get("dock")
            self._intervencion(t, "web", f"Reset carrito{f' en E{dock}' if dock else ''}")
            self._reset(t, int(dock) if dock else None)
        elif accion == "reiniciar_vuelta":
            self._intervencion(t, "web", "Reiniciar vuelta")
            self._reiniciar_vuelta(t)
        elif accion == "declarar":
            subtipo = str(orden.get("subtipo", "fisica"))
            if subtipo not in ("fisica", "web", "teleoperacion", "software"):
                subtipo = "fisica"
            self._intervencion(t, subtipo, str(orden.get("detalle", "declarada en el tablero")))

    # ------------------------------------------------------------------ paso

    def paso(self, t: float) -> Salidas:
        dt = 0.0 if self._t_prev is None else max(0.0, min(0.5, t - self._t_prev))
        self._t_prev = t
        self.t = t
        if self.cfg.usar_odom is False or t - self._t_odom_real > self.cfg.t_odom_viejo:
            self._integrar_comando(dt)
        pausa = self.motivo_pausa()
        v = w = 0.0
        if pausa is None:
            self.t_activo += dt
            v, w = self._maquina(t, dt)
        if (v, w) != (0.0, 0.0) or (self._v_cmd, self._w_cmd) != (0.0, 0.0):
            self._t_quieto = t
        self._v_cmd, self._w_cmd = v, w
        self._telemetria(t)
        out = self._out
        out.v, out.w = v, w
        out.log.extend(self.ejecutor.avisos)
        self.ejecutor.avisos.clear()
        self._out = Salidas()
        return out

    def _integrar_comando(self, dt: float) -> None:
        o = self.odom
        th = o.th + self._w_cmd * dt / 2
        self.odom = Pose2D(
            o.x + self._v_cmd * dt * math.cos(th),
            o.y + self._v_cmd * dt * math.sin(th),
            envolver(o.th + self._w_cmd * dt),
        )

    def motivo_pausa(self) -> str | None:
        if self.estado in (ESPERA, FIN):
            return "sin carrera"
        if self.estop:
            return "E-stop"
        if self.bandera_rc == "roja" or self.fase == "roja":
            return "bandera roja"
        if not self.enlace_ok or self.t - self.t_enlace > self.cfg.t_enlace:
            return "sin broker"
        if not self.autorizado:
            return "sin turno"
        return None

    # -------------------------------------------------------- máquina de estados

    def _cambiar(self, estado: str) -> None:
        if estado != self.estado:
            self._out.log.append(f"{self.estado} → {estado}")
            self.estado = estado

    def _maquina(self, t: float, dt: float) -> tuple[float, float]:
        if self.fase == "fin" and self.corriendo:
            self._terminar(t, "Race Control terminó la tanda")
            return 0.0, 0.0
        if self.estado == CUENTA:
            if t - self.t_cuenta >= self.cfg.t_cuenta:
                self.t_inicio = t
                self.vuelta = VueltaEnCurso(1, t, t)
                self._empezar_parada(t, self.cfg.dock_inicial)
            return 0.0, 0.0
        if self.estado == NAVEGANDO:
            v, w = self.ejecutor.paso(self.odom, self._rumbo_control(), dt)
            if not self.ejecutor.activo:
                self._empezar_parada(t, self.dock_objetivo, llegada_dx=-self.cfg.predock)
            return v, w
        if self.estado == ACOPLANDO:
            return self._acoplar(t, dt)
        if self.estado in (ESPERANDO, INTERCAMBIO):
            self._esperar_estacion(t)
            return 0.0, 0.0
        return 0.0, 0.0

    # ------------------------------------------------------------- arranque

    def puede_iniciar(self) -> bool:
        return (
            self.estado == ESPERA
            and self.autorizado
            and self.fase in FASES_CON_TURNO
            and self.enlace_ok
        )

    def _ordenar_iniciar(self, t: float) -> None:
        if not self.puede_iniciar():
            self._out.log.append("Iniciar ignorado: no hay turno, fase o enlace")
            return
        self.corriendo = True
        self.t_cuenta = t
        self._cambiar(CUENTA)

    # ---------------------------------------------------------------- parada

    def _empezar_parada(self, t: float, dock: int, llegada_dx: float = 0.0) -> None:
        self.ejecutor.cancelar()
        self.dock_objetivo = dock
        self.parada = Parada(dock=dock, llegada=t, t_fase=self.t_activo, pieza_antes=self.pieza,
                             llegada_dx=llegada_dx, t_freno=t)
        self.info_estacion[dock]["estado_carrito"] = "acoplando"
        self._cambiar(ACOPLANDO)

    def _tags_recientes(self, dock: int, desde: float) -> list[LecturaTag]:
        return [x for x in self._tags if x.id == dock and x.t >= desde]

    def _medida_fusionada(self, p: "Parada", muestras: list[LecturaTag]) -> PoseDock | None:
        """Pose en el dock con el giro fusionado; None si antes hay que centrar el tag."""
        c = self.cfg
        # Cuánto se desvía el tag de donde debería verse con el carro alineado.
        desvio = statistics.median(x.rumbo_cam for x in muestras) - c.rumbo_ref
        if abs(desvio) > c.max_centrar and p.centrados < 3:
            p.centrados += 1
            self._out.log.append(f"E{p.dock}: tag a {desvio:+.1f}° de donde debe verse: giro hacia él")
            self._mover(p, [Giro(math.radians(desvio))])
            return None
        giro_tag = statistics.median(x.pose.dth for x in muestras)
        rumbo = self._rumbo_control()
        if p.th0 is None:
            p.th0, p.r0 = giro_tag, rumbo
        else:
            actual = p.th0 + math.degrees(envolver(rumbo - p.r0))
            p.th0 += c.k_fusion * (giro_tag - actual)
        th = p.th0 + math.degrees(envolver(rumbo - p.r0))
        return _mediana([x.con_rumbo(th) for x in muestras])

    def _acoplar(self, t: float, dt: float) -> tuple[float, float]:
        p = self.parada
        assert p is not None
        c = self.cfg
        if not p.midiendo:
            v, w = self.ejecutor.paso(self.odom, self._rumbo_control(), dt)
            if not self.ejecutor.activo and p.al_centro:
                # Llegó al centro de la cruz por odometría (desde allí no se ve el tag).
                p.t_freno = t
                p.despues = dock_desde_global(p.dock, self.pose)
                self._out.log.append(
                    f"E{p.dock}: en el centro de la cruz ({p.despues.error_pos * 100:.1f} cm, "
                    f"{p.despues.dth:.1f}°)")
                self._solicitar(t, p)
                return 0.0, 0.0
            if not self.ejecutor.activo:
                p.midiendo = True
                p.t_fase = self.t_activo
                p.muestras = []
                p.t_desde = t
                p.t_freno = t
            return v, w
        transcurrido = self.t_activo - p.t_fase
        if transcurrido < c.t_asentar:
            p.t_desde = t
            return 0.0, 0.0
        muestras = self._tags_recientes(p.dock, p.t_desde)
        inicial = p.antes is None and p.llegada_dx == 0.0 and p.dock == c.dock_inicial
        n = c.n_rumbo if p.th0 is None else c.n_muestras
        if len(muestras) >= n or (
            len(muestras) >= 3 and transcurrido >= c.t_asentar + c.t_medir + 1.0
        ):
            if not p.autonomo:
                p.centrados = 3  # en las paradas normales no gira para centrar el tag: no se mueve
            medida = self._medida_fusionada(p, muestras[-n:])
            if medida is not None:
                tp, ta = (c.tol_pos_inicial, c.tol_ang_inicial) if inicial else (c.tol_pos, c.tol_ang)
                if not p.autonomo and not medida.dentro(tp, ta):
                    # Parada con el carro fuera de tolerancia: NO corrige moviéndose (ni un cm). Espera quieto
                    # a que lo reposicionen (o FALLA al vencer t_espera_inicial).
                    if t - p.t_aviso >= 2.0:
                        p.t_aviso = t
                        self._out.log.append(
                            f"E{p.dock}: fuera de tolerancia ({medida.error_pos * 100:.1f} cm, "
                            f"{medida.dth:.1f}°): no me muevo; acerque el carro a mano")
                    p.t_desde = t
                    if transcurrido >= c.t_asentar + c.t_espera_inicial:
                        self._falla(t, f"E{p.dock}: fuera de tolerancia tras "
                                       f"{c.t_espera_inicial:.0f} s")
                    return 0.0, 0.0
                p.centrados = 0
                self._medicion(t, p, medida)
        elif not p.autonomo:
            # Sin tag: quieto en las paradas normales. Moverse a ciegas lo desubica más que esperar.
            if transcurrido >= c.t_asentar + c.t_espera_inicial:
                self._falla(t, f"E{p.dock}: no veo el tag tras {c.t_espera_inicial:.0f} s")
        elif len(muestras) == 0 and transcurrido >= c.t_asentar + min(c.t_sin_tag, 1.4) \
                and p.barrido < len(c.barrido_deg):
            # Tras un Reset: no ve el tag, quizá quedó torcido. Gira a buscarlo.
            previo = c.barrido_deg[p.barrido - 1] if p.barrido else 0.0
            p.barrido += 1
            self._out.log.append(f"E{p.dock}: no veo el tag, giro a buscarlo "
                                 f"({c.barrido_deg[p.barrido - 1]:+.0f}°)")
            self._mover(p, [Giro(math.radians(c.barrido_deg[p.barrido - 1] - previo))])
        elif transcurrido >= c.t_asentar + c.t_sin_tag:
            # Tampoco girando: vuelve al rumbo, retrocede y mide otra vez.
            plan: list[Primitiva] = []
            if p.barrido:
                plan.append(Giro(math.radians(-c.barrido_deg[p.barrido - 1])))
            p.barrido = 0
            if p.llegada_dx <= -0.35 and p.acercamientos < 4:
                p.acercamientos += 1
                p.llegada_dx += 0.20
                self._out.log.append(f"E{p.dock}: no veo el tag desde lejos, me acerco 20 cm")
                self._mover(p, plan + [Avance(0.20)])
            elif self._gastar_reintento(t, p, "no se ve el tag"):
                self._mover(p, plan + [Avance(-0.10)])
        return 0.0, 0.0

    def _medicion(self, t: float, p: Parada, medida: PoseDock) -> None:
        c = self.cfg
        global_medida = self._marco_tag(p.dock).componer(medida.como_pose())
        p.barrido = 0
        if p.antes is None:
            # Error de llegada: respecto a donde el tramo debía dejarlo.
            p.antes = PoseDock(medida.dx - p.llegada_dx, medida.dy, medida.dth)
            self._calibrar(p.dock, global_medida)
        self._fijar_pose_global(global_medida)  # reset map → odom
        self._out.ros.append(
            ("medicion", {"t": t, "dock": p.dock, "dx": medida.dx, "dy": medida.dy,
                          "dth": medida.dth, "reintentos": p.reintentos})
        )
        if medida.dentro(c.tol_pos, c.tol_ang):
            if self._hay_offset(p.dock) and not p.al_centro:
                # Ve el tag desde un punto corrido de la cruz: va al centro (donde el brazo deja
                # el cubo) por odometría y recién allí pide el pit.
                p.al_centro = True
                q = dock_desde_global(p.dock, self.pose)
                self._out.log.append(
                    f"E{p.dock}: voy al centro de la cruz ({q.dx * 100:+.1f} cm, {q.dy * 100:+.1f} cm)")
                self._mover(p, plan_acople(q, c.tol_lateral, c.retroceso))
                return
            p.despues = medida
            self._solicitar(t, p)
            return
        if p.aproximado:
            if not self._gastar_reintento(
                t, p, f"acople fuera ({medida.error_pos * 100:.1f} cm, {medida.dth:.1f}°)"
            ):
                return
        p.aproximado = True
        self._mover(p, plan_acople(medida, c.tol_lateral, c.retroceso))

    def _mover(self, p: Parada, plan: list[Primitiva]) -> None:
        p.midiendo = False
        self.ejecutor.cargar(plan, self.escalas.cd, self.escalas.ca)

    def _gastar_reintento(self, t: float, p: Parada, motivo: str) -> bool:
        """Usa un reintento automático. Si no quedan, pasa a FALLA y devuelve False."""
        if p.reintentos >= self.cfg.max_reintentos:
            self._falla(t, f"E{p.dock}: {motivo} tras {p.reintentos} reintentos")
            return False
        p.reintentos += 1
        self.info_estacion[p.dock]["estado_carrito"] = "reintento"
        self._publicar_evento(t, "reintento", estacion=p.dock, detalle=motivo)
        self._out.log.append(f"reintento {p.reintentos} en E{p.dock}: {motivo}")
        return True

    def _falla(self, t: float, motivo: str) -> None:
        self.ejecutor.cancelar()
        if self.parada is not None:
            self.parada.motivo_falla = motivo
            self.info_estacion[self.parada.dock]["estado_carrito"] = "falla"
        self.motivo_falla = motivo
        self._out.log.append(f"FALLA: {motivo}")
        self._cambiar(FALLA)

    # ------------------------------------------------------------ estación

    def _solicitar(self, t: float, p: Parada) -> None:
        p.enviada = False
        p.t_solicitud = self.t_activo
        self.info_estacion[p.dock]["estado_carrito"] = "esperando"
        self._cambiar(ESPERANDO)
        self._enviar_si_lista(t, p)

    def _enviar_si_lista(self, t: float, p: Parada) -> None:
        """Manda la solicitud cuando la estación está ESPERANDO (o si no se sabe su estado).
        Tras un rechazo la estación pasa un rato en LISTA: mandarla antes la haría rechazar
        otra vez y gastaría un reintento."""
        if p.enviada:
            return
        estado = self.estaciones.get(p.dock, "?")
        esperando = self.t_activo - p.t_solicitud
        if estado not in ("ESPERANDO", "?") and esperando < self.cfg.t_espera_estacion:
            return
        assert p.despues is not None
        d = p.despues
        self._publicar(
            contrato.t_solicitud(p.dock),
            contrato.solicitud(t, self.cfg.equipo, p.dock, d.dx, d.dy, d.dth, self.pieza),
        )
        p.enviada = True
        p.t_solicitud = self.t_activo

    def _estado_estacion(self, n: int) -> None:
        p = self.parada
        if p is None or p.dock != n:
            return
        if self.estado == ESPERANDO and self.estaciones[n] == "CAMBIANDO":
            self.info_estacion[n]["estado_carrito"] = "intercambiando"
            self._cambiar(INTERCAMBIO)

    def _esperar_estacion(self, t: float) -> None:
        p = self.parada
        assert p is not None
        if not p.enviada:
            self._enviar_si_lista(t, p)
            return
        if self.t_activo - p.t_solicitud > self.cfg.t_respuesta:
            self._rechazo(t, p, "la estación no respondió")

    def _resultado_estacion(self, t: float, n: int, msg: dict[str, Any]) -> None:
        p = self.parada
        if p is None or p.dock != n or self.estado not in (ESPERANDO, INTERCAMBIO) \
                or not p.enviada:
            return
        if msg.get("ok"):
            self.pieza = msg.get("pieza_dejo")
            self._publicar_evento(t, "pit_ok", estacion=n)
            self._salir(t, p, msg)
        else:
            motivo = msg.get("motivo") or msg.get("error") or "rechazada"
            self._rechazo(t, p, f"estación: {motivo}")

    def _rechazo(self, t: float, p: Parada, motivo: str) -> None:
        if self._gastar_reintento(t, p, motivo):
            # Vuelve a medir (y a corregir si hace falta) y reenvía.
            p.midiendo = True
            p.t_fase = self.t_activo
            p.muestras = []
            self._cambiar(ACOPLANDO)

    # --------------------------------------------------------------- salida

    def _salir(self, t: float, p: Parada, resultado: dict[str, Any]) -> None:
        self._cambiar(SALIENDO)
        vuelta = self.vuelta
        assert vuelta is not None and p.antes is not None and p.despues is not None
        t_pit = t - p.t_freno
        fila = {
            "vuelta": vuelta.numero,
            "estacion": p.dock,
            "llegada": round(p.llegada, 3),
            "tiempo_pit": round(t_pit, 2),
            "tiempo_parada": round(t - p.llegada, 2),
            "error_pos_antes": round(p.antes.error_pos, 4),
            "error_ang_antes": round(p.antes.error_ang, 2),
            "error_pos_despues": round(p.despues.error_pos, 4),
            "error_ang_despues": round(p.despues.error_ang, 2),
            "reintentos": p.reintentos,
            "cd": round(self.escalas.cd, 4),
            "ca": round(self.escalas.ca, 4),
            "pieza": self.pieza or "",
            "t_cambio": resultado.get("t_cambio"),
        }
        self.pits.append(fila)
        self._out.registros.append(("pits", fila))
        self.info_estacion[p.dock].update(
            estado_carrito="listo",
            t_pit=fila["tiempo_pit"],
            error_antes=fila["error_pos_antes"],
            error_despues=fila["error_pos_despues"],
        )
        vuelta.sectores[p.dock] = t - vuelta.t_ultimo
        vuelta.t_ultimo = t
        if not vuelta.estaciones or vuelta.estaciones[-1] != p.dock:
            vuelta.estaciones.append(p.dock)
        if p.dock == 4:
            self._cerrar_vuelta(t, vuelta)
            if vuelta.numero >= self.cfg.vueltas:
                self._terminar(t, "vueltas completas")
                return
            self.vuelta = VueltaEnCurso(vuelta.numero + 1, t, t)
        self._navegar_a(t, siguiente_dock(p.dock))

    def _navegar_a(self, t: float, dock: int) -> None:
        self.dock_objetivo = dock
        self.parada = None
        self._tramo_inicio = self.pose
        self.ejecutor.reiniciar_contadores()
        destino = self._marco_tag(dock).componer(Pose2D(-self.cfg.predock, 0.0, 0.0))
        plan = plan_tramo(self.pose, destino)
        self.ejecutor.cargar(plan, self.escalas.cd, self.escalas.ca)
        self._out.ros.append(("plan", {"t": t, "destino": dock, "plan": [str(x) for x in plan]}))
        self._cambiar(NAVEGANDO)

    def _calibrar(self, dock: int, llegada: Pose2D) -> None:
        inicio = self._tramo_inicio
        if inicio is None:
            return
        self._tramo_inicio = None
        dist_real = llegada.distancia(inicio)
        giro_real = envolver(llegada.th - inicio.th)
        reg = self.escalas.actualizar(
            dist_real, self.ejecutor.dist_odom, giro_real, self.ejecutor.giro_odom
        )
        reg.update(dock=dock, dist_real=dist_real, dist_odom=self.ejecutor.dist_odom,
                   giro_real=giro_real, giro_odom=self.ejecutor.giro_odom)
        self._out.ros.append(("calibracion", reg))

    def _cerrar_vuelta(self, t: float, v: VueltaEnCurso) -> None:
        valida = v.estaciones == [1, 2, 3, 4]
        fila = {
            "vuelta": v.numero,
            "inicio": round(v.t_inicio, 3),
            "fin": round(t, 3),
            "tiempo": round(t - v.t_inicio, 2),
            # Sectores del reglamento: S1 E1→E2, S2 E2→E3, S3 E3→E4 y S4 E4→E1 (el que abre
            # esta vuelta; en la vuelta 1 es la salida más el pit de E1).
            "s1": round(v.sectores.get(2, 0.0), 2),
            "s2": round(v.sectores.get(3, 0.0), 2),
            "s3": round(v.sectores.get(4, 0.0), 2),
            "s4": round(v.sectores.get(1, 0.0), 2),
            "intervenciones": v.intervenciones,
            "valida": valida,
        }
        self.vueltas.append(fila)
        self._out.registros.append(("vueltas", fila))
        self._publicar(
            contrato.t_vuelta(self.cfg.equipo),
            contrato.vuelta(t, self.cfg.equipo, v.numero, v.t_inicio, t, list(v.estaciones),
                            sectores=[fila["s1"], fila["s2"], fila["s3"], fila["s4"]]),
        )

    def _terminar(self, t: float, motivo: str) -> None:
        self.ejecutor.cancelar()
        self.corriendo = False
        self._out.log.append(f"FIN: {motivo}")
        self._cambiar(FIN)

    # ------------------------------------------------------- intervenciones

    def _intervencion(self, t: float, subtipo: str, descripcion: str) -> None:
        if not self.corriendo:
            self._out.log.append(f"antes del inicio, no cuenta: {descripcion}")
            return
        fila = {"tiempo": round(t, 3), "tipo": subtipo, "origen": "web",
                "descripcion": descripcion}
        self.intervenciones.append(fila)
        self._out.registros.append(("intervenciones", fila))
        if self.vuelta is not None:
            self.vuelta.intervenciones += 1
        self._publicar_evento(t, "intervencion", subtipo=subtipo, detalle=descripcion)

    def _reset(self, t: float, dock: int | None) -> None:
        self.estop = False
        if not self.corriendo:
            if dock:
                self.dock_objetivo = dock
                self._fijar_pose_global(self._marco_tag(dock))
            return
        if self.estado == FIN:
            return
        if self.estado == CUENTA:
            return
        self.ejecutor.cancelar()
        self._tramo_inicio = None  # el tramo no sirve para calibrar si alguien tocó el carrito
        self._empezar_parada(t, dock or self.dock_objetivo)
        if self.parada is not None:
            self.parada.autonomo = True  # con solo el Reset, el carro se acomoda por su cuenta

    def _reiniciar_vuelta(self, t: float) -> None:
        if not self.corriendo or self.vuelta is None:
            return
        self.vuelta = VueltaEnCurso(self.vuelta.numero, t, t)
        self.estop = False
        self._tramo_inicio = None
        if self.dock_objetivo == 1 and self.estado in (ACOPLANDO, FALLA):
            self._empezar_parada(t, 1)
        else:
            self._navegar_a(t, 1)

    # ---------------------------------------------------------- publicación

    def _publicar(self, topico: str, msg: dict[str, Any], qos: int = 1) -> None:
        self._out.mqtt.append((topico, msg, qos, False))

    def _publicar_evento(self, t: float, tipo: str, **kw: Any) -> None:
        self._publicar(contrato.t_evento(self.cfg.equipo), contrato.evento(t, self.cfg.equipo,
                                                                         tipo, **kw))

    def _telemetria(self, t: float) -> None:
        if t - self._t_telemetria < self.cfg.periodo_telemetria:
            return
        self._t_telemetria = t
        p = self.pose
        extra: dict[str, Any] = {
            "pose": {"x": round(p.x, 3), "y": round(p.y, 3), "th": round(math.degrees(p.th), 1)},
            "velocidad": round(self._v_cmd, 3),
            "w": round(self._w_cmd, 3),
            "vuelta": self.vuelta.numero if self.vuelta else 0,
            "estado": self.estado,
            "pieza": self.pieza,
            "cd": round(self.escalas.cd, 4),
            "ca": round(self.escalas.ca, 4),
        }
        if self.bateria is not None:
            extra["bateria"] = round(self.bateria, 2)
        self._out.mqtt.append(
            (contrato.t_telemetria(self.cfg.equipo),
             contrato.telemetria(t, self.cfg.equipo, **extra), 0, False)
        )

    # ------------------------------------------------------------- tablero

    def bandera_tablero(self) -> str:
        if self.estado == FIN and self.vueltas:
            return "cuadros"
        if self.estop or self.bandera_rc == "roja" or self.fase == "roja":
            return "roja"
        if self.estado == FALLA or (self.parada is not None and self.parada.reintentos > 0):
            return "amarilla"
        return "verde"

    def estado_tablero(self) -> dict[str, Any]:
        p = self.pose
        cron = (self.t - self.t_inicio) if self.corriendo and self.estado != CUENTA else 0.0
        if self.estado == FIN and self.vueltas:
            cron = self.vueltas[-1]["fin"] - self.t_inicio
        return {
            "t": self.t,
            "equipo": self.cfg.equipo,
            "estado": self.estado,
            "pausa": self.motivo_pausa() if self.estado not in (ESPERA, FIN) else None,
            "motivo_falla": self.motivo_falla if self.estado == FALLA else "",
            "fase": self.fase,
            "autorizado": self.autorizado,
            "puede_iniciar": self.puede_iniciar(),
            "cuenta": max(0.0, self.cfg.t_cuenta - (self.t - self.t_cuenta))
            if self.estado == CUENTA else None,
            "corriendo": self.corriendo,
            "cronometro": cron,
            "vuelta": self.vuelta.numero if self.vuelta else 0,
            "vueltas_total": self.cfg.vueltas,
            "vuelta_actual": {
                "sectores": self.vuelta.sectores if self.vuelta else {},
                "t_inicio": self.vuelta.t_inicio if self.vuelta else None,
            },
            "vueltas": self.vueltas,
            "pits": self.pits[-12:],
            "dock_objetivo": self.dock_objetivo,
            "estaciones": {
                n: {"mqtt": self.estaciones[n], **self.info_estacion[n]} for n in DOCKS
            },
            "pieza": self.pieza,
            "cd": self.escalas.cd,
            "ca": self.escalas.ca,
            "v": self._v_cmd,
            "w": self._w_cmd,
            "bateria": self.bateria,
            "pose": {"x": p.x, "y": p.y, "th": math.degrees(p.th)},
            "ultimo_tag": self.ultimo_tag,
            "bandera": self.bandera_tablero(),
            "intervenciones": self.intervenciones,
            "estop": self.estop,
        }


def _mediana(muestras: list[PoseDock]) -> PoseDock:
    return PoseDock(
        statistics.median(m.dx for m in muestras),
        statistics.median(m.dy for m in muestras),
        statistics.median(m.dth for m in muestras),
    )
