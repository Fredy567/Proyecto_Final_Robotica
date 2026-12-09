# Evidencia de la tanda real (4-dic-2026)

Copiar aquí la carpeta `tanda_20260717_201208` (el reloj del Pi5 marcaba 2026-07-17) que generó
el carrito en `~/granprix_evidencia/`: `videos/lapNN.mp4`, `bags/tanda/`, `sensores.csv`,
`vueltas.csv`, `pits.csv`, `intervenciones.csv` y `mensajes.csv`. Los videos y el bag pesan
~1 GB; si no caben en el repositorio, subirlos al enlace de la plataforma del curso y dejarlo
anotado aquí.

Validar antes de entregar: `python herramientas/validar_evidencia.py evidencia/tanda_20260717_201208`.

`carrito_usado_en_tanda.yaml` es la configuración **exacta** con la que corrió la tanda del 4-dic
(escalas iniciales 0.95 / 0.98). El `carrito/granprix_carrito/config/carrito.yaml` del repositorio
trae en cambio los valores **recomendados** para la próxima tanda (escalas 0.975 / 1.20, las que
el carrito aprendió), así que los dos archivos difieren a propósito.

Aquí ya están `pits.csv`, `vueltas.csv` e `intervenciones.csv` de la tanda real
(`tanda_20260717_201208/`). Faltan por copiar los archivos pesados: `sensores.csv`,
`mensajes.csv`, `videos/` y `bags/`.
