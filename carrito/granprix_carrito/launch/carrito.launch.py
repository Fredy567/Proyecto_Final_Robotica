"""Lanza los 4 nodos del carrito con la misma carpeta de evidencia.

    ros2 launch granprix_carrito carrito.launch.py
    ros2 launch granprix_carrito carrito.launch.py equipo:=7 config:=/ruta/carrito.yaml

Antes: el bringup de Yahboom (motores, odometría, IMU) ya corriendo, y en el entorno
    export ROS_DOMAIN_ID=<equipo>   y   export ROS_LOCALHOST_ONLY=1
(en Jazzy: export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST).
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodos(context, *_args, **_kwargs):
    config = LaunchConfiguration("config").perform(context)
    equipo_txt = LaunchConfiguration("equipo").perform(context)
    carpeta = os.path.expanduser(LaunchConfiguration("evidencia").perform(context))
    tanda = os.path.join(carpeta, "tanda_" + time.strftime("%Y%m%d_%H%M%S"))
    comunes = {"carpeta_tanda": tanda}
    if equipo_txt:
        comunes["equipo"] = int(equipo_txt)
    acciones = [LogInfo(msg=f"evidencia de esta tanda en {tanda}")]
    for ejecutable in ("piloto", "camara_apriltag", "puente_mqtt", "grabador"):
        acciones.append(Node(
            package="granprix_carrito",
            executable=ejecutable,
            name=ejecutable,
            parameters=[config, comunes],
            output="screen",
            respawn=ejecutable != "piloto",  # el piloto no se reinicia solo: perdería la carrera
            respawn_delay=2.0,
        ))
    return acciones


def generate_launch_description():
    defecto = os.path.join(get_package_share_directory("granprix_carrito"), "config",
                           "carrito.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=defecto),
        DeclareLaunchArgument("equipo", default_value=os.environ.get("GRANPRIX_EQUIPO", "")),
        DeclareLaunchArgument("evidencia", default_value="~/granprix_evidencia"),
        OpaqueFunction(function=_nodos),
    ])
