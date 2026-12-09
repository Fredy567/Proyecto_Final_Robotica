"""Prueba de movimiento sin carrera ni broker. Requiere el launch corriendo (para la cámara).

    # entrar al dock 4 desde donde esté el carro, mirando el tag:
    python3 -m granprix_carrito.nodos.prueba_nodo --ros-args -p modo:=acople -p dock:=4
    # avanzar 50 cm en línea recta (para medir la escala de distancia con cinta):
    python3 -m granprix_carrito.nodos.prueba_nodo --ros-args -p modo:=tramo -p distancia:=0.5
    # girar 90° sin avanzar:
    python3 -m granprix_carrito.nodos.prueba_nodo --ros-args -p modo:=tramo \
        -p distancia:=0.0 -p giro:=90.0

Ctrl+C detiene el carro en cualquier momento.
"""

from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from granprix_carrito.nucleo.geometria import LecturaTag, Pose2D, PoseDock
from granprix_carrito.nucleo.piloto import ConfigPiloto
from granprix_carrito.nucleo.prueba import PruebaMovimiento

from .comun import QOS_SENSOR, ahora, leer_json, parametros, yaw_de_cuaternion


class NodoPrueba(Node):
    def __init__(self) -> None:
        super().__init__("prueba_movimiento")
        p = parametros(self, {
            "modo": "acople", "dock": 1, "distancia": 0.5, "giro": 0.0, "intentos": 3,
            "v_max": 0.08, "w_max": 0.5, "escala_dist": 1.0, "escala_giro": 1.0,
            "topico_odom": "/odom_raw", "topico_imu": "/imu", "usar_imu": True,
        })
        self.p = p
        cfg = ConfigPiloto(v_max=p["v_max"], w_max=p["w_max"])
        self.prueba = PruebaMovimiento(cfg, modo=p["modo"], dock=int(p["dock"]),
                                       distancia=float(p["distancia"]), giro_deg=float(p["giro"]),
                                       intentos=int(p["intentos"]), cd=p["escala_dist"],
                                       ca=p["escala_giro"])
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, p["topico_odom"], self._odom, QOS_SENSOR)
        self.create_subscription(Imu, p["topico_imu"], self._imu, QOS_SENSOR)
        self.create_subscription(String, "/tag/medicion", self._tag, QOS_SENSOR)
        self.odom: Pose2D | None = None
        self.rumbo_imu = 0.0
        self.sesgo = 0.0
        self.n_sesgo = 0
        self.t_imu: float | None = None
        self.tags: list[LecturaTag] = []
        self.t0 = ahora()
        self.t_prev = self.t0
        self.n_log = 0
        self.get_logger().info(f"prueba {p['modo']}: quieto 1 s para medir el giróscopo…")
        self.timer = self.create_timer(0.05, self._paso)

    def _odom(self, m: Odometry) -> None:
        pp = m.pose.pose
        self.odom = Pose2D(pp.position.x, pp.position.y, yaw_de_cuaternion(pp.orientation))

    def _imu(self, m: Imu) -> None:
        t = ahora()
        wz = m.angular_velocity.z
        if t - self.t0 < 1.0:  # carrito quieto: sesgo del giróscopo
            self.n_sesgo += 1
            self.sesgo += (wz - self.sesgo) / self.n_sesgo
        elif self.t_imu is not None:
            self.rumbo_imu += (wz - self.sesgo) * min(0.2, t - self.t_imu)
        self.t_imu = t

    def _tag(self, m: String) -> None:
        d = leer_json(m)
        if not d:
            return
        if "f" not in d:
            self.get_logger().error("la cámara no manda f/l: copien el camara_nodo.py nuevo",
                                    once=True)
            return
        self.tags.append(LecturaTag(float(d["t"]), int(d["id"]),
                                    PoseDock(float(d["dx"]), float(d["dy"]), float(d["dth"])),
                                    float(d["f"]), float(d["l"]), float(d["rumbo_cam"])))
        self.tags = self.tags[-40:]

    def _paso(self) -> None:
        t = ahora()
        dt, self.t_prev = t - self.t_prev, t
        if t - self.t0 < 1.0:
            return
        if self.odom is None:
            self.get_logger().warn(f"no llega odometría por {self.p['topico_odom']}", once=True)
            return
        imu_ok = self.p["usar_imu"] and self.t_imu is not None and t - self.t_imu < 0.5
        rumbo = self.rumbo_imu if imu_ok else self.odom.th
        v, w = self.prueba.paso(t, self.odom, rumbo, dt, self.tags)
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        self.pub.publish(tw)
        for linea in self.prueba.log[self.n_log:]:
            self.get_logger().info(linea)
        self.n_log = len(self.prueba.log)
        if self.prueba.terminado:
            self.parar()
            self.get_logger().info(f"resultado: {self.prueba.resultado}")
            raise SystemExit

    def parar(self) -> None:
        for _ in range(3):
            self.pub.publish(Twist())
            time.sleep(0.02)


def main() -> None:
    rclpy.init()
    nodo = NodoPrueba()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        nodo.parar()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
