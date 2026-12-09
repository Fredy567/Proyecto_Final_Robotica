# Contexto de avance — Equipo 4, GranPrix Delivery Semiautónomo (ESAN)

Corte: lunes 2026-12-07, 17:00. **Entrega hoy a las 18:00.** Plan: congelar código a las 17:30 y dedicar 17:30–18:00 a entregables.

## 1. Sistema

- **Carro:** Yahboom MicroROS-Pi5, ROS 2 Humble en el contenedor `ros2_dev`. IP 10.42.0.1, tablero http://10.42.0.1:8080, `ROS_DOMAIN_ID` 20.
- **Brazo:** JetCobot en una Jetson (`/home/jetson`, JupyterLab en 172.32.1.142:8888).
- **Batería del carro:** 7.80 V, al límite (mínimo recomendado 8.2 V). El topic `/battery` va en décimas de voltio; 70.00 V indica que está cargando.

## 2. Rúbrica (20 pts)

| Criterio | Pts |
|---|---|
| Tanda | 4 |
| Pit | 3 |
| Estación | 3 |
| Tablero | 2 |
| Evidencia | 3 |
| Autonomía | 3 |

Autonomía: 0 intervenciones = 3, 1–2 = 2, 3–5 = 1, 6 o más = 0. Cada botón web (Reset, Reiniciar vuelta, E-stop) cuenta como 1 intervención. Lo físico, el teleop y lo declarado por software cuenta 1 cada uno.

## 3. Estado del carro

**Funciona:** máquina de estados del piloto (ESPERA → CUENTA → ACOPLANDO → ESPERANDO → INTERCAMBIO → SALIENDO → NAVEGANDO → … → FIN), puente MQTT, tablero y pista local con 4 estaciones simuladas. Pruebas: 21 pytest del carrito OK; en `sim`, 23 OK, 2 omitidas y **1 falla** (`test_empujon_a_mitad_de_tramo`, depende de la búsqueda de tag que se quitó a propósito).

**Cambios de hoy en `piloto.py`:**
1. En E1 (salida) no se mueve: ni centra el tag ni corrige.
2. Luego se extendió a **todas las paradas (E1–E4)**: ya no gira, retrocede ni se acerca buscando el tag, y no corrige la posición.
   - Si el tag se ve fuera de tolerancia (>3.9 cm o >5.9°), queda quieto y avisa en el log "no me muevo; acerque el carro a mano".
   - Si no ve el tag, espera quieto.
   - En ambos casos, tras `t_espera_inicial = 90 s` pasa a FALLA (antes eran 30 s, que provocaban FALLA por 0.3 cm de más).
3. `pista_local.py` ganó la opción `--reales N` para no simular la estación N (para probar con el brazo real).

**Parámetros del yaml:** `escala_dist_inicial` 0.95; `escala_giro_inicial` 1.15 (1.30 giraba de menos, 0.87 de más; se iba a probar **1.00**, aún sin respuesta "corto/pasado/justo"); `predock` 0.0; `rumbo_ref` 7.5; `max_reintentos` 6; `usar_imu` false.

**Problemas abiertos:**
- **Camino en diagonal E1 → E2.** Sospecha principal: escala del giro de ~90° al salir de E1, más ruido del yaw del tag a 25–40 cm (±5–12°).
- **La salida de E1 exige ≤3.9 cm / 5.9°.** Con 4.0–4.4 cm hubo FALLA y 3 Reset (3 intervenciones). Se debe colocar el carro a menos de 3 cm y ±3° (viendo "Último tag" en el tablero) y marcar la posición con cinta.
- **Sin corrección propia, el carro depende de llegar bien a cada parada.** La estación rechaza si queda a más de 4 cm. Si no llega bien, hay que empujarlo a mano dentro de los 90 s o cae en FALLA (cuenta intervención). Fue decisión explícita del equipo.
- **Intervenciones acumuladas en las pruebas:** varios Reset web y 1 E-stop. Aún no hay una tanda limpia de 4 vueltas.

**Estado de instalación del último `piloto.py` (38743 bytes):** pendiente de confirmar. Verificación: `grep -c "acerque el carro a mano"` sobre el `piloto.py` del workspace debe dar 1. Un intento anterior falló porque el `scp` se ejecutó dentro del carro en vez de desde el PC.

## 4. Estado del brazo

- Script `pick_place_simple.py` (Jetson, `/home/jetson`) con poses en `pick_place_poses.json` (respaldos `*_FINAL`).
- Resultado: **1 casilla (E1), 3/3 intentos exitosos, ~8.0 s dentro del pit.** Agarra, eleva por encima del carro y deposita.
- Pinza: abrir 100, cerrar 5; lecturas vacía 6, con pieza 19, tolerancia 6.5.
- Problemas resueltos: giro excesivo de J6, empujar el cubo al bajar (se añadió `alto_origen`), `--lineal` que paraba arriba.
- **Pendiente:** E2/E3 con intercambio doble sin probar. No se hizo pick and place para el resto de cubos.

## 5. Enlace brazo ↔ carro

- `estacion_brazo.py` escrito y probado en local. Cubre solo E1. Uso: `python3 estacion_brazo.py --broker 10.42.0.1 --estacion 1` (con `--sin-brazo` para ensayo en seco). Necesita `pick_place_simple.py` y `pick_place_poses.json` en la misma carpeta.
- Para probar: desde la Jetson `ping -c 2 10.42.0.1` y conexión al puerto 1883; en T3 usar `--reales 1`.
- **Estado: sin probar con el carro real. Solo se intenta si el carro queda bien y la red funciona (ventana 17:00–17:30).**

Contrato MQTT: `granprix/estacion/N/solicitud` (pose dx, dy, dth y pieza), `/resultado`, `/estado` (LIBRE, ESPERANDO, CAMBIANDO, LISTA, OFFLINE), `granprix/carrera/bandera`, `granprix/carrera/estado`, `granprix/estN/turno`.

## 6. Comandos para levantar

Matar todo (T1, host `pi@roscar1`):
```
sudo pkill -f puente_mqtt; sudo pkill -f granprix_carrito; sudo pkill -f supervisor_provisional; sudo pkill -f pista_local; sleep 3; pgrep -fa "puente_mqtt|supervisor_provisional|pista_local|granprix_carrito" || echo LIMPIO
```
T3 (contenedor):
```
cd /root/yahboomcar_ws/capytown_eqNN_final
python3 herramientas/pista_local.py --equipo 4
```
T2 (contenedor), después de T3:
```
source /root/yahboomcar_ws/capytown_eqNN_final/carrito/install/setup.bash
ros2 launch granprix_carrito carrito.launch.py equipo:=4 config:=/root/yahboomcar_ws/capytown_eqNN_final/carrito/granprix_carrito/config/carrito.yaml
```
Sin `config:=` arranca "SIN BROKER" con escalas 1.000.

Subir un archivo al carro: `scp` **desde PowerShell del PC**, nunca desde el terminal del carro, y luego `cp` al workspace.

## 7. Pendiente antes de las 18:00

1. Confirmar la instalación del último `piloto.py` y hacer una tanda limpia (kill-all, T3, T2; carro centrado en E1 antes de Iniciar).
2. Resolver la diagonal: probar `escala_giro_inicial` 1.00 y responder corto, pasado o justo.
3. (Opcional) Probar el enlace brazo ↔ carro.
4. A las 17:30: congelar código.
5. Entregables: evidencia (videos, bag, CSVs), informe, README con **números reales** (escala de giro final, intervenciones reales, resultado del brazo), apellidos en el README, tag `v1.0-final` en el repo.
6. Actualizar las menciones de `escala_giro 1.20` en informe, README y manual. El manual de Part 1 (visión y medición) admite añadir su explicación si hay tiempo.

## 8. Archivos de referencia

`piloto.py`, `pista_local.py`, `pick_place_simple.py`, `estacion_brazo.py` e `INSTALAR.md` (qué archivo va dónde). Entregables ya generados: `informe.pdf`, `capytown_eqNN_final_v2.zip`, `COMANDOS_CARRO.md`, `codigo_carrito.zip`, `README.md`, `piloto_nodo.py`.
