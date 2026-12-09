"""Piezas que comparten los nodos ROS 2 del carrito."""

from __future__ import annotations

import json
import math
import os
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

QOS_CONFIABLE = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
QOS_SENSOR = qos_profile_sensor_data


def ahora() -> float:
    """Hora común (NTP de Race Control): la del sistema, no la de ROS."""
    return time.time()


def yaw_de_cuaternion(q: Any) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def json_msg(datos: dict[str, Any]) -> String:
    m = String()
    m.data = json.dumps(datos, ensure_ascii=False, default=float)
    return m


def leer_json(m: String) -> dict[str, Any] | None:
    try:
        d = json.loads(m.data)
    except ValueError:
        return None
    return d if isinstance(d, dict) else None


def carpeta_tanda(node: Node) -> Path:
    """Carpeta de evidencia de esta tanda (la fija el launch para todos los nodos)."""
    node.declare_parameter("carpeta_tanda", "")
    valor = node.get_parameter("carpeta_tanda").value or os.path.expanduser(
        "~/granprix_evidencia/tanda_" + time.strftime("%Y%m%d_%H%M%S")
    )
    ruta = Path(os.path.expanduser(str(valor)))
    ruta.mkdir(parents=True, exist_ok=True)
    return ruta


def parametros(node: Node, valores: dict[str, Any]) -> dict[str, Any]:
    """Declara los parámetros con su valor por defecto y devuelve los valores efectivos."""
    salida = {}
    for nombre, defecto in valores.items():
        node.declare_parameter(nombre, defecto)
        salida[nombre] = node.get_parameter(nombre).value
    return salida


class SuscripcionBateria:
    """La batería puede venir como BatteryState, Float32, Float64 o UInt16 según la imagen de
    Yahboom. Mira el tipo real del tópico y se suscribe cuando aparece."""

    TIPOS = {
        "sensor_msgs/msg/BatteryState": ("sensor_msgs.msg", "BatteryState"),
        "std_msgs/msg/Float32": ("std_msgs.msg", "Float32"),
        "std_msgs/msg/Float64": ("std_msgs.msg", "Float64"),
        "std_msgs/msg/UInt16": ("std_msgs.msg", "UInt16"),
        "std_msgs/msg/Int32": ("std_msgs.msg", "Int32"),
    }

    def __init__(self, node: Node, topico: str, escala: float, fn: Callable[[float], None]):
        self.node, self.topico, self.escala, self.fn = node, topico, escala, fn
        self.sub = None
        self.timer = node.create_timer(2.0, self._intentar)

    def _intentar(self) -> None:
        if self.sub is not None or not self.topico:
            self.timer.cancel()
            return
        for nombre, tipos in self.node.get_topic_names_and_types():
            if nombre != self.topico:
                continue
            for tipo in tipos:
                if tipo in self.TIPOS:
                    modulo, clase = self.TIPOS[tipo]
                    cls = getattr(__import__(modulo, fromlist=[clase]), clase)
                    self.sub = self.node.create_subscription(cls, self.topico, self._recibir,
                                                             QOS_SENSOR)
                    self.node.get_logger().info(f"batería: {self.topico} ({tipo})")
                    self.timer.cancel()
                    return

    def _recibir(self, m: Any) -> None:
        valor = float(m.voltage) if hasattr(m, "voltage") else float(m.data)
        self.fn(valor * self.escala)
