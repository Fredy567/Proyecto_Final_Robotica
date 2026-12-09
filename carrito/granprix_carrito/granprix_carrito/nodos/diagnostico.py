"""Revisa que el carrito tenga lo que el piloto necesita, antes de la primera prueba.

    ros2 run granprix_carrito diagnostico

Lista los tópicos de Yahboom que se esperan, su tipo y su frecuencia, y dice qué poner en
config/carrito.yaml si los nombres son otros.
"""

from __future__ import annotations

import time
from collections import defaultdict

import rclpy
from rclpy.node import Node

from .comun import QOS_SENSOR

CANDIDATOS = {
    "odometría (topico_odom)": ["/odom", "/odom_raw", "/odometry/filtered"],
    "IMU (topico_imu)": ["/imu", "/imu/data", "/imu/data_raw"],
    "batería (topico_bateria)": ["/battery", "/battery_state", "/voltage"],
    "LiDAR": ["/scan"],
    "cámara (topico_imagen, opcional)": ["/image_raw", "/camera/image_raw", "/usb_cam/image_raw",
                                         "/camera/color/image_raw"],
}


def main() -> None:
    rclpy.init()
    nodo = Node("granprix_diagnostico")
    time.sleep(1.0)
    rclpy.spin_once(nodo, timeout_sec=1.0)
    tipos = dict(nodo.get_topic_names_and_types())
    conteo: dict[str, int] = defaultdict(int)
    subs = []
    for lista in CANDIDATOS.values():
        for t in lista:
            if t in tipos:
                modulo, _, clase = tipos[t][0].replace("/msg/", "/").partition("/")
                try:
                    cls = getattr(__import__(f"{modulo}.msg", fromlist=[clase]), clase)
                except (ImportError, AttributeError):
                    continue
                subs.append(nodo.create_subscription(
                    cls, t, lambda _m, t=t: conteo.__setitem__(t, conteo[t] + 1), QOS_SENSOR))
    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    print("\n== Tópicos del carrito (3 s de muestra)")
    for que, lista in CANDIDATOS.items():
        vistos = [t for t in lista if t in tipos]
        if not vistos:
            print(f"  ✗ {que}: ninguno de {lista}")
        for t in vistos:
            print(f"  ✓ {que}: {t}  [{tipos[t][0]}]  {conteo[t] / 3:.1f} Hz")
    cmd = nodo.get_subscriptions_info_by_topic("/cmd_vel")
    print(f"  {'✓' if cmd else '✗'} /cmd_vel: {len(cmd)} suscriptor(es) (la placa debe escucharlo)")
    print("\nSi un nombre no es el de config/carrito.yaml, cámbienlo allí. Para la batería el\n"
          "tipo se detecta solo; ajusten escala_bateria si el valor no está en voltios.")
    nodo.destroy_node()
    rclpy.shutdown()
