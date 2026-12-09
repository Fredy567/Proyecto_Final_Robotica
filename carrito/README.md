# carrito · paquete ROS 2 `granprix_carrito`

| Nodo | Qué hace |
|---|---|
| `piloto` | Máquina de estados de la carrera, ejecutor de tramos, acople, escalas, reset de pose, CSV de vueltas, pits e intervenciones. Publica `/cmd_vel` y TF `map → odom` |
| `camara_apriltag` | Cámara → pose en el dock (`/tag/medicion`), video por vuelta, JPEG para el tablero |
| `puente_mqtt` | Único nodo con red: MQTT ↔ ROS, enlace con el broker (`/granprix/enlace`), tablero web en :8080, `mensajes.csv` |
| `grabador` | `sensores.csv` a 10 Hz y `ros2 bag` de la tanda |
| `diagnostico` | Revisa los tópicos de Yahboom antes de probar |

```bash
ros2 launch granprix_carrito carrito.launch.py equipo:=NN
```

La lógica está en `granprix_carrito/nucleo/` y no depende de ROS: se prueba con `pytest` y con
`sim/simulador_carrera.py`. Ver el README de la raíz para la puesta en marcha.
