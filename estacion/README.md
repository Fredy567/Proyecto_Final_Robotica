# estacion · app del equipo para el JetCobot

- `src/app_equipo/`: la estrategia (`EstrategiaGranPrix.cambiar(pose, pieza_trae)`), con los cuatro
  roles, la compensación de la pose del carrito y las bandejas. Es lo que el curso despliega en
  `/opt/granprix/app_equipo` (documento 02).
- `src/supervisor_provisional/`: supervisor MQTT según el documento 02, para probar mientras el
  curso no entregue el suyo. Incluye el freno (bandera roja, tiempo máximo, sin broker más de
  3 s) y la caja de trabajo.
- `config/estaciones.yaml`: poses enseñadas. **Las que trae son provisionales.**

```bash
pip install -r requirements.txt
PYTHONPATH=src python -m supervisor_provisional --estacion 2 --simulado --broker 192.168.50.10
PYTHONPATH=src python -m supervisor_provisional --estacion 2 --puerto-serie /dev/ttyUSB0
pytest tests
```

Convención de la pose que manda el carrito: `dx` hacia el tag (rumbo de llegada), `dy` a la
izquierda del carrito, en metros; `dth` en grados, antihorario positivo.
