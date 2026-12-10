# capytown_eqNN_final · GranPrix Delivery Semiautónomo

Código del equipo NN para el reto final: el **carrito** (Yahboom MicroROS-Pi5, ROS 2) y la
**estación** (JetCobot), escritos sobre el contrato MQTT de `granprix-esan` (`pc-race/contrato/`).

> **Estado (9-dic-2026, antes de la exposición).** Tanda real `tanda_20260717_222835` (CSV en
> `evidencia/`): el carrito completó **4 vueltas**, mejor vuelta **3:02,0**. **No fueron autónomas:**
> el carro solo ve el tag desde un punto desplazado del centro de la cruz de cada estación, creía que
> ese punto era la cruz y el tramo siguiente salía en **diagonal**; hubo que reposicionarlo e
> intervenir (detalle en `intervenciones.csv`). Escalas aprendidas: `escala_dist_inicial` 0,96 y
> `escala_giro_inicial` 1,19. **Brazo JetCobot:** ciclo de pit 3/3 correctos, **~7,9 s** por pit.
> **Enlace carro↔brazo (MQTT, red del laboratorio, carro en 172.32.1.31):** probado en simulación
> (`--sin-brazo`); **no se probó físicamente el carro con el brazo**. E2–E4 se simularon.
> Causa de la diagonal y arreglo propuesto (desplazamiento por estación `offset_cruz`, rama
> `offset-cruz`, **sin probar en pista**) en `contexto_avance.md`.

| Integrantes | IP del carrito | Tablero | Sensores | Odometría visual |
|---|---|---|---|---|
| Fredy Alonso Toribio Sotelo, Madeline Trisha Chavez Cervantes, Walter Alexander Yucra Leyva , Nilser Maier Villalobos Sernaque y Harold Lincoln Payco Espinoza · ESAN, equipo 4 · Prof. Marks Calderón Niquin (S-003 y S-004) | 10.42.0.1 (hotspot) / 172.32.1.31 (red del laboratorio) | http://10.42.0.1:8080 (o http://172.32.1.31:8080) | encoders (odometría de ruedas `/odom_raw`), cámara con AprilTag, batería. IMU no usada para el rumbo (`usar_imu: false`); LiDAR no usado | no |

## Qué hay

```
carrito/granprix_carrito/       paquete ROS 2 (ament_python)
  granprix_carrito/nucleo/      lógica sin ROS: geometría, visión del tag, escalas, piloto, contrato
  granprix_carrito/nodos/       piloto, camara_apriltag, puente_mqtt (+ tablero web), grabador, diagnostico
  granprix_carrito/web/         tablero de pits (HTML, se sirve desde el carrito en :8080)
  config/carrito.yaml           parámetros (lo que hay que medir está marcado con  # MEDIR)
  launch/carrito.launch.py
estacion/
  src/app_equipo/               estrategia de cambio de pieza (roles E1–E4) y adaptadores del brazo
  src/supervisor_provisional/   supervisor MQTT mientras el curso no entregue el suyo
  config/estaciones.yaml        poses del brazo (PROVISIONALES: hay que enseñarlas)
  herramientas/                 probar_brazo.py, calibrar_estacion.py
  deploy/                       servicio systemd y deploy.sh a las 4 Jetson
sim/                            carrera simulada de punta a punta y sus pruebas
herramientas/                   validar_evidencia.py, calibrar_camara.py
vendor/granprix                 repositorio del curso como submódulo (sin modificar)
```

## Cómo funciona

**Un tramo.** Al salir de un dock el carrito conoce su pose real (la midió con el tag). Planea
`giro = atan2(Δy, Δx) − θ` y `distancia = hipot(Δx, Δy)` hasta un punto **25 cm antes** de la cruz
del siguiente dock, y lo ejecuta contra la odometría: pide `distancia / cd` a las ruedas y
`giro / ca` al giróscopo. En las rectas sostiene el rumbo con la odometría de las ruedas (la IMU quedó apagada en la prueba real).

**Un pit** (máquina de estados `NAVEGANDO → ACOPLANDO → ESPERANDO → INTERCAMBIO → SALIENDO`):

1. **Medir.** Frena, espera 0,25 s y toma la mediana de 5 lecturas del tag. Eso da el *error antes*.
2. **Recalibrar.** Compara lo recorrido de verdad (tag a tag) con lo que contó la odometría y
   actualiza `cd` y `ca` con un filtro exponencial (α = 0,3, paso máximo 0,05).
3. **Reset de pose.** Corrige `map → odom` con la pose medida (REP-105).
4. **Acoplar.** Gira hacia la cruz, avanza y endereza (esta entrada es gratis). Si queda fuera de
   3,9 cm / 5,9° (el reglamento pide 4 cm / 6°), corrige otra vez: **reintento** (hasta 6 en la configuración final, automáticos, no son intervención).
5. **Solicitar.** Cuando la estación está `ESPERANDO`, publica `granprix/estacion/<n>/solicitud`
   con su pose `(dx, dy, dth)`. Si la estación rechaza, vuelve a medir y reenvía (otro reintento).
6. Con `resultado ok` actualiza la pieza a bordo, guarda la fila en `pits.csv` y sale.

Sin tag, sin respuesta o sin reintentos queda en **FALLA** y hace falta un humano (botón *Reset en
Ex* del tablero, que cuenta 1 intervención).

**Pausas.** E-stop, bandera roja, más de 1,5 s sin broker o sin turno: `/cmd_vel = 0` y los
temporizadores se congelan. Al volver la bandera verde o el broker sigue solo.

**Estación.** `cuna = cuna_nominal + R(eje_dock)·[(dx, dy) + R(dth)·c − c]`, con `c` la cuna en el
carrito (0, −110 mm). La pinza además gira `dth`. E1 carga A, E2 cambia A por B, E3 cambia B por C
y E4 descarga C. Las ranuras usadas se guardan en disco para no repetir una vacía tras un reinicio.

## Probar sin hardware

```bash
pip install pytest opencv-python numpy pyyaml          # en una laptop
GRANPRIX_VENDOR=vendor/granprix pytest                  # 47 pruebas, ~20 s
python sim/simulador_carrera.py                         # una carrera completa, con resumen
python sim/simulador_carrera.py --vision-real           # renderiza el tag y usa la visión real
```

La simulación junta el piloto del carrito (el mismo código del Pi5), las 4 estaciones con el
supervisor y un brazo simulado, y un Race Control mínimo. El "mundo" tiene errores que el carrito
no conoce (la odometría cuenta 6 % de más, deriva lateral, sesgo del giróscopo). Las pruebas
cubren: 4 vueltas limpias, mensajes validados con los modelos pydantic del contrato, vueltas
validadas con `pc_race.dominio.vuelta.evaluar_vuelta`, un empujón a mitad de tramo, una estación
que falla una vez, bandera roja, corte del broker (se detiene en 1,5 s) y FALLA + Reset (cuenta
exactamente 1 intervención).

## Resultado de la prueba real (4-dic-2026)

| Dato | Valor |
|---|---|
| Vuelta 1 | válida, **11:12,9** (sectores 107,4 · 413,8 · 116,9 · 34,8 s) |
| Vuelta 2 | incompleta; tanda detenida por batería agotada (6,8 V) |
| Paradas registradas | error antes 6–15 cm / 4–21° → después 1,4–3,6 cm / 1,9–4,4° |
| Intervenciones | 6 web: *Reset* en E3 (×4), *Reset* en E4, *E-stop* |
| Estaciones | simuladas con `pista_local.py`; brazo JetCobot **no probado** |

**Causa raíz.** El carrito llegaba a cada estación con ~14 cm y 15–20° de error de rumbo, de
forma sistemática. La escala de giro con que arrancaba (0,98) estaba lejos de la real y el
estimador la fue corrigiendo durante la vuelta (1,00 → 1,21). **Para la siguiente tanda** el YAML
ya arranca con `escala_giro_inicial: 1.19` y `escala_dist_inicial: 0.96`. Además: batería ≥ 8,2 V
antes de cada tanda, tags a 40 cm de la cruz y, como mejora pendiente, sostener el rumbo en la
recta con la IMU u odometría visual.

Evidencia de la tanda real: carpeta `evidencia/` (ver su README).

## Puesta en marcha del carrito

1. **Red y entorno** (en `~/.bashrc` del Pi5, o del contenedor si la imagen de Yahboom usa Docker):

   ```bash
   export ROS_DOMAIN_ID=NN            # número del equipo
   export ROS_LOCALHOST_ONLY=1        # en Jazzy: export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   export GRANPRIX_EQUIPO=NN
   export GRANPRIX_BROKER=127.0.0.1   # en la prueba real el broker corrió en el propio carrito (pista_local.py)
   ```

2. **Dependencias y compilación.**

   ```bash
   sudo apt install python3-paho-mqtt python3-opencv     # o pip install paho-mqtt opencv-python
   pip install pupil-apriltags                           # opcional; si no, usa cv2.aruco
   cd ~/ws && ln -s ~/capytown_eqNN_final/carrito/granprix_carrito src/
   colcon build --packages-select granprix_carrito && source install/setup.bash
   ```

3. **Diagnóstico.** Con el bringup de Yahboom corriendo: `ros2 run granprix_carrito diagnostico`.
   Si los tópicos de odometría, IMU o batería se llaman distinto, cámbienlos en `config/carrito.yaml`.

4. **Medir y calibrar la cámara** (marcado `# MEDIR` en el YAML): `cam_x`, `cam_y`, la
   inclinación y `tag_x` en la pista. Calibren con `python herramientas/calibrar_camara.py`
   (tablero de ajedrez) y peguen `fx, fy, cx, cy, distorsion`. Verifiquen el enfoque a 28 cm.
   Imprimir los tags: `python vendor/granprix/estacion/herramientas/herramienta_apriltag.py crear --id 1-4 --tamano-mm 60`.

5. **Comprobar la visión.** Pongan el carrito en la cruz de un dock y miren *Último tag* en el
   tablero: debe dar menos de 1 cm y 1°. Muevan el carrito 5 cm a cada lado y comprueben el signo
   (dx positivo = pasado de la cruz hacia el tag, dy positivo = corrido a la izquierda).

6. **Primera prueba, con brazos simulados.** En una laptop: Mosquitto, Race Control de pruebas
   (`vendor/granprix/pc-race`, creen una tanda con su equipo y pasen a carrera) y las 4
   estaciones simuladas, una terminal por estación:
   `PYTHONPATH=estacion/src python -m supervisor_provisional --estacion N --simulado --broker <IP laptop>`.
   En el carrito: `ros2 launch granprix_carrito carrito.launch.py` y pulsar **Iniciar** en el
   tablero. Empiecen con `v_max: 0.10` y suban.

7. **Escalas.** Tras 2 o 3 tramos `cd` y `ca` deben quedarse quietas (columna *Escala* del
   tablero). Copien los valores a `escala_dist_inicial` y `escala_giro_inicial` para arrancar ya
   calibrados.

## Puesta en marcha de las estaciones

```bash
pip install -r estacion/requirements.txt
python estacion/herramientas/probar_brazo.py --puerto-serie /dev/ttyUSB0     # pinza y reposo
python estacion/herramientas/calibrar_estacion.py --estacion 1 eje           # cuna + eje del dock
python estacion/herramientas/calibrar_estacion.py --estacion 1 almacen       # 4 ranuras
python estacion/herramientas/calibrar_estacion.py --estacion 2 recepcion     # 4 ranuras (E2–E4)
python estacion/herramientas/calibrar_estacion.py --estacion 1 probar-cuna --dx 0.03 --dth 5
python estacion/herramientas/probar_brazo.py --estacion 2 --ciclo            # mide el tiempo del cambio
```

Después `deploy/deploy.sh` copia `estacion/` a las 4 Jetson y reinicia el servicio `app-equipo`
(una vez: `deploy/app-equipo.service` en systemd y `/etc/granprix/estacion.env` con el número de
estación).

## Día de carrera

- [ ] `ROS_DOMAIN_ID`, NTP sincronizado con Race Control (`chronyc tracking`, error < 50 ms).
- [ ] Batería cargada; el tablero abre en `http://IP:8080` y muestra *broker* en verde.
- [ ] Carrito en la cruz de E1 mirando al tag; *Último tag* < 1 cm.
- [ ] Almacenes reiniciados: `python -m supervisor_provisional ... --reiniciar-almacen` (o borrar `~/.granprix/`).
- [ ] Pulsar **Iniciar** solo cuando el tablero lo habilite (turno + fase).
- [ ] Al terminar: `python herramientas/validar_evidencia.py ~/granprix_evidencia/tanda_…` y copiar la carpeta al repositorio.

## Riesgos y pendientes

- **El pit de 10 s en E2 y E3.** Cambiar la pieza son dos tomas con el brazo. Con el brazo simulado
  a 200 mm/s se estiman unos 14–15 s, contra 7–8 s en E1 y E4. Hay que medirlo con
  `probar_brazo.py --ciclo` y, si no cabe, subir velocidades, bajar `altura_aprox_mm` o acortar
  los recorridos entre la cuna y las bandejas. El carrito no frena por esto, pero queda registrado.
- **Supervisor provisional.** El curso aún no entrega `supervisor_estacion` (su `estacion/README.md`
  lo marca *Pendiente*). Este sigue el documento 02. Cuando salga el oficial, se entrega solo
  `estacion/src/app_equipo/`.
- **Turno por estación.** Race Control todavía no publica `granprix/estacion/<n>/turno`; mientras
  tanto el supervisor acepta a cualquier equipo de la tanda en curso (`carrera/estado`).
- **pymycobot.** `brazo_jetcobot.py` está escrito para su API, pero sin probar con el brazo; el puerto
  serie y los baudios dependen de la imagen de la Jetson.
- **Tópicos de Yahboom.** Los nombres de odometría, IMU y batería dependen de la imagen: usen el
  diagnóstico.

## Diferencias con el enunciado

- El repositorio del curso no tiene `plantillas/`, `guardian/`, `docks/dock_frames.yaml`,
  `estacion_simulada/` ni `evaluacion/validador_evidencia.py` que menciona el PDF. En su lugar:
  el guardián es `BrazoConFreno` (caja de trabajo, velocidad, congelar), la pose de cada dock se
  enseña con `calibrar_estacion.py`, y `herramientas/validar_evidencia.py` revisa lo de la sección 9.
- La estación usa la cinemática inversa del propio JetCobot (`send_coords`) y no MoveIt2: menos
  piezas y menos latencia.
- Los mensajes siguen el contrato del repositorio (`pieza_trae`, `pieza_dejo`, `t_cambio`, estados en
  mayúsculas), que difiere en nombres de la tabla del PDF.
- `pits.csv` agrega `tiempo_parada` (desde que llega al punto previo) y `t_cambio` (lo que tardó el
  brazo); `tiempo_pit` es desde el último frenado hasta que arranca, como pide el reglamento.
