"""Nodo grabador: sensores.csv a 10 Hz y el ros2 bag de toda la tanda.

El bag arranca cuando el piloto pasa a carrera (tras «Iniciar») y se cierra al terminar o al
apagar el nodo. Tópicos por defecto los de la sección 9 del reto.
"""

from __future__ import annotations

import shutil
import signal
import subprocess

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from granprix_carrito.nucleo.evidencia import Evidencia

from .comun import (
    QOS_SENSOR,
    SuscripcionBateria,
    ahora,
    carpeta_tanda,
    leer_json,
    parametros,
    yaw_de_cuaternion,
)

TOPICOS_BAG = ["/odom", "/cmd_vel", "/tf", "/tf_static", "/imu", "/battery", "/pit/medicion",
               "/pit/calibracion", "/pit/plan", "/tag/medicion", "/scan"]


class NodoGrabador(Node):
    def __init__(self) -> None:
        super().__init__("grabador")
        p = parametros(self, {
            "topico_odom": "/odom", "topico_imu": "/imu", "topico_bateria": "/battery",
            "escala_bateria": 1.0, "grabar_bag": True, "topicos_bag": TOPICOS_BAG,
        })
        self.p = p
        self.carpeta = carpeta_tanda(self)
        self.evidencia = Evidencia(self.carpeta, ["sensores"])
        self.fila: dict[str, float] = {}
        self.create_subscription(Odometry, p["topico_odom"], self._odom, QOS_SENSOR)
        self.create_subscription(Imu, p["topico_imu"], self._imu, QOS_SENSOR)
        self.create_subscription(String, "/granprix/estado_carrito", self._estado, 10)
        self.bateria = SuscripcionBateria(self, p["topico_bateria"], p["escala_bateria"],
                                          lambda v: self.fila.__setitem__("bateria", v))
        self.bag: subprocess.Popen[bytes] | None = None
        self._bag_hecho = False
        self.create_timer(0.1, self._escribir)

    def _odom(self, m: Odometry) -> None:
        pp, tw = m.pose.pose, m.twist.twist
        self.fila.update(x=pp.position.x, y=pp.position.y, th=yaw_de_cuaternion(pp.orientation),
                         v=tw.linear.x, w=tw.angular.z)

    def _imu(self, m: Imu) -> None:
        a, g = m.linear_acceleration, m.angular_velocity
        self.fila.update(ax=a.x, ay=a.y, az=a.z, gx=g.x, gy=g.y, gz=g.z)

    def _escribir(self) -> None:
        if self.fila:
            self.evidencia.escribir("sensores", {"t": round(ahora(), 3), **self.fila})

    def _estado(self, m: String) -> None:
        d = leer_json(m) or {}
        if not self.p["grabar_bag"]:
            return
        if d.get("corriendo") and self.bag is None and not self._bag_hecho:
            self._iniciar_bag()
        elif d.get("estado") == "FIN" and self.bag is not None:
            self._parar_bag()

    def _iniciar_bag(self) -> None:
        if shutil.which("ros2") is None:
            self.get_logger().error("no encuentro `ros2` para grabar el bag")
            self._bag_hecho = True
            return
        destino = self.carpeta / "bags" / "tanda"
        destino.parent.mkdir(parents=True, exist_ok=True)
        if destino.exists():
            destino = destino.with_name(f"tanda_{int(ahora())}")
        cmd = ["ros2", "bag", "record", "-o", str(destino), *self.p["topicos_bag"]]
        self.get_logger().info("bag: " + " ".join(cmd))
        self.bag = subprocess.Popen(cmd)

    def _parar_bag(self) -> None:
        if self.bag is None:
            return
        self.bag.send_signal(signal.SIGINT)
        try:
            self.bag.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.bag.kill()
        self.bag = None
        self._bag_hecho = True
        self.get_logger().info("bag cerrado")

    def detener(self) -> None:
        self._parar_bag()
        self.evidencia.cerrar()


def main() -> None:
    rclpy.init()
    nodo = NodoGrabador()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
