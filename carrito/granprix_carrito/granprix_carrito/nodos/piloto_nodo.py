"""Nodo piloto: corre el `Piloto` del núcleo a 20 Hz y lo conecta con ROS 2.

Entra: /odom, /imu, batería, /tag/medicion (cámara), /granprix/entrada (MQTT vía puente),
       /granprix/enlace, /granprix/orden (tablero).
Sale:  /cmd_vel, /granprix/salida (hacia MQTT), /granprix/estado_carrito (tablero, 5 Hz),
       /pit/medicion, /pit/calibracion, /pit/plan, TF map → odom, y los CSV de evidencia.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from granprix_carrito.nucleo.calibracion import EstimadorEscalas
from granprix_carrito.nucleo.evidencia import Evidencia
from granprix_carrito.nucleo.geometria import Pose2D, PoseDock
from granprix_carrito.nucleo.piloto import ESPERA, FIN, ConfigPiloto, Piloto

from .comun import (
    QOS_CONFIABLE,
    QOS_SENSOR,
    SuscripcionBateria,
    ahora,
    carpeta_tanda,
    json_msg,
    leer_json,
    parametros,
    yaw_de_cuaternion,
)

PARAMS_PILOTO = {
    "equipo": 1, "vueltas": 4, "dock_inicial": 1,
    "v_max": 0.12, "v_min": 0.03, "w_max": 0.6, "w_min": 0.18, "acel": 0.3, "acel_ang": 1.5,
    "k_v": 1.2, "k_w": 2.0, "k_rumbo": 1.5, "tol_avance": 0.005, "tol_giro_deg": 1.0,
    "tol_pos": 0.03, "tol_ang": 4.5, "tol_lateral": 0.022, "retroceso": 0.18, "predock": 0.25,
    "max_reintentos": 2, "n_muestras": 5, "t_asentar": 0.25, "t_medir": 1.5, "t_sin_tag": 2.5,
    "t_respuesta": 20.0, "t_espera_estacion": 6.0, "t_cuenta": 3.0, "t_enlace": 1.5,
    "usar_odom": True, "usar_imu": True, "rumbo_ref": 0.0,
    "offset_cruz": [0.0] * 12,
}


class NodoPiloto(Node):
    def __init__(self) -> None:
        super().__init__("piloto")
        p = parametros(self, PARAMS_PILOTO)
        q = parametros(self, {
            "topico_odom": "/odom", "topico_imu": "/imu", "topico_bateria": "/battery",
            "escala_bateria": 1.0, "frecuencia": 20.0,
            "escala_dist_inicial": 1.0, "escala_giro_inicial": 1.0, "alfa_escalas": 0.3,
            # Qué número de tag hay en cada dock, en orden E1, E2, E3, E4 (si la pista los
            # tiene cambiados). Ej.: [1, 3, 2, 4] = en el dock E2 está pegado el tag 3.
            "ids_tags": [1, 2, 3, 4],
        })
        self.ids_tags = [int(x) for x in q["ids_tags"]]
        cfg = ConfigPiloto(**{k: v for k, v in p.items() if k != "tol_giro_deg"})
        cfg.tol_giro = math.radians(p["tol_giro_deg"])
        escalas = EstimadorEscalas(cd=q["escala_dist_inicial"], ca=q["escala_giro_inicial"],
                                   alfa=q["alfa_escalas"])
        self.piloto = Piloto(cfg, escalas)
        self.carpeta = carpeta_tanda(self)
        self.evidencia = Evidencia(self.carpeta, ["vueltas", "pits", "intervenciones"])
        self.get_logger().info(f"equipo {cfg.equipo}, evidencia en {self.carpeta}")

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_salida = self.create_publisher(String, "/granprix/salida", QOS_CONFIABLE)
        self.pub_estado = self.create_publisher(String, "/granprix/estado_carrito", 10)
        self.pub_pit = {
            n: self.create_publisher(String, f"/pit/{n}", QOS_CONFIABLE)
            for n in ("medicion", "calibracion", "plan")
        }
        self.tf = TransformBroadcaster(self)

        self.create_subscription(Odometry, q["topico_odom"], self._odom, QOS_SENSOR)
        self.create_subscription(Imu, q["topico_imu"], self._imu, QOS_SENSOR)
        self.create_subscription(String, "/tag/medicion", self._tag, QOS_SENSOR)
        self.create_subscription(String, "/granprix/entrada", self._entrada, QOS_CONFIABLE)
        self.create_subscription(Bool, "/granprix/enlace", self._enlace, 10)
        self.create_subscription(String, "/granprix/orden", self._orden, QOS_CONFIABLE)
        self.bateria = SuscripcionBateria(self, q["topico_bateria"], q["escala_bateria"],
                                          self.piloto.recibir_bateria)

        self._ultimo_cmd = (0.0, 0.0)
        self._n = 0
        self.create_timer(1.0 / q["frecuencia"], self._paso)

    # ------------------------------------------------------------ entradas

    def _odom(self, m: Odometry) -> None:
        pp = m.pose.pose
        self.piloto.recibir_odom(ahora(), Pose2D(pp.position.x, pp.position.y,
                                                 yaw_de_cuaternion(pp.orientation)))

    def _imu(self, m: Imu) -> None:
        self.piloto.recibir_imu(ahora(), m.angular_velocity.z)

    def _tag(self, m: String) -> None:
        d = leer_json(m)
        if d and int(d["id"]) in self.ids_tags:
            dock = self.ids_tags.index(int(d["id"])) + 1
            self.piloto.recibir_tag(float(d["t"]), dock,
                                    PoseDock(float(d["dx"]), float(d["dy"]), float(d["dth"])),
                                    float(d.get("distancia", 0.0)),
                                    f=d.get("f"), l=d.get("l"), rumbo_cam=d.get("rumbo_cam"))

    def _entrada(self, m: String) -> None:
        d = leer_json(m)
        if d and isinstance(d.get("msg"), dict):
            self.piloto.recibir_mqtt(ahora(), str(d["topico"]), d["msg"])

    def _enlace(self, m: Bool) -> None:
        self.piloto.recibir_enlace(ahora(), bool(m.data))

    def _orden(self, m: String) -> None:
        d = leer_json(m)
        if d:
            self.get_logger().info(f"orden del tablero: {d}")
            self.piloto.recibir_orden(ahora(), d)

    # ---------------------------------------------------------------- paso

    def _paso(self) -> None:
        t = ahora()
        out = self.piloto.paso(t)
        cmd = (out.v, out.w)
        corriendo = self.piloto.estado not in (ESPERA, FIN)
        # Antes del inicio no se pisa /cmd_vel (deja mover el carrito para ubicarlo).
        if corriendo or cmd != (0.0, 0.0) or self._ultimo_cmd != (0.0, 0.0):
            tw = Twist()
            tw.linear.x, tw.angular.z = cmd
            self.pub_cmd.publish(tw)
        self._ultimo_cmd = cmd
        for topico, msg, qos, retain in out.mqtt:
            self.pub_salida.publish(json_msg({"topico": topico, "msg": msg, "qos": qos,
                                              "retain": retain}))
        for nombre, fila in out.registros:
            self.evidencia.escribir(nombre, fila)
        for nombre, datos in out.ros:
            self.pub_pit[nombre].publish(json_msg(datos))
        for linea in out.log:
            self.get_logger().info(linea)
        self._n += 1
        if self._n % 2 == 0:
            self._publicar_tf()
        if self._n % 4 == 0:
            self.pub_estado.publish(json_msg(self.piloto.estado_tablero()))

    def _publicar_tf(self) -> None:
        mo = self.piloto.map_odom
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "map"
        tf.child_frame_id = "odom"
        tf.transform.translation.x = mo.x
        tf.transform.translation.y = mo.y
        tf.transform.rotation.z = math.sin(mo.th / 2)
        tf.transform.rotation.w = math.cos(mo.th / 2)
        self.tf.sendTransform(tf)

    def detener(self) -> None:
        self.pub_cmd.publish(Twist())
        self.evidencia.cerrar()


def main() -> None:
    rclpy.init()
    nodo = NodoPiloto()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
