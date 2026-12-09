import math
import sys
from concurrent.futures import Future
from pathlib import Path

import pytest

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "src"))

from app_equipo.brazo_simulado import BrazoSimulado  # noqa: E402
from app_equipo.configuracion import cargar  # noqa: E402
from app_equipo.estrategia import Almacen, EstrategiaGranPrix, cuna_compensada  # noqa: E402
from app_equipo.tipos import PoseDock  # noqa: E402
from supervisor_provisional.nucleo import (  # noqa: E402
    CAMBIANDO,
    ESPERANDO,
    LIBRE,
    LISTA,
    BrazoConFreno,
    ConfigSupervisor,
    SupervisorEstacion,
)

CONFIG = RAIZ / "config" / "estaciones.yaml"


class EjecutorInmediato:
    def submit(self, fn, *args):
        f: Future = Future()
        try:
            f.set_result(fn(*args))
        except Exception as e:  # noqa: BLE001
            f.set_exception(e)
        return f


def estrategia(n, tmp_path, brazo=None):
    cfg = cargar(CONFIG, n)
    brazo = brazo or BrazoSimulado()
    alm = Almacen(tmp_path / f"a{n}.json", len(cfg.almacen), len(cfg.recepcion))
    return EstrategiaGranPrix(cfg, brazo, alm, dormir=lambda s: None), brazo


def test_cuna_sin_error_es_la_nominal():
    cfg = cargar(CONFIG, 2)
    assert cuna_compensada(cfg, PoseDock(0, 0, 0)) == pytest.approx(cfg.cuna_nominal)


def test_cuna_compensa_avance_y_giro():
    cfg = cargar(CONFIG, 2)  # eje_x_dock_deg = -90: el rumbo del carrito es -y del brazo
    x, y, z, *_ = cfg.cuna_nominal
    c = cuna_compensada(cfg, PoseDock(0.02, 0.0, 0.0))
    assert (c[0], c[1]) == pytest.approx((x, y - 20))
    # Girar 90° alrededor del centro lleva la cuna de (0,-110) a (110, 0) en el dock.
    c = cuna_compensada(cfg, PoseDock(0, 0, 90))
    ddx, ddy = 110, 110  # (110,0) - (0,-110)
    e = math.radians(-90)
    esperado = (x + math.cos(e) * ddx - math.sin(e) * ddy,
                y + math.sin(e) * ddx + math.cos(e) * ddy)
    assert (c[0], c[1]) == pytest.approx(esperado)
    assert c[5] == pytest.approx(cfg.cuna_nominal[5] + 90)


@pytest.mark.parametrize(
    "n,trae,entrega,tomas",
    [(1, None, "A", 1), (2, "A", "B", 2), (3, "B", "C", 2), (4, "C", None, 1)],
)
def test_roles(tmp_path, n, trae, entrega, tomas):
    e, brazo = estrategia(n, tmp_path)
    r = e.cambiar(PoseDock(0.01, -0.01, 2.0), trae)
    assert r.ok and r.pieza_dejo == entrega
    cierres = [o for o in brazo.ordenes if o[0] == "pinza" and o[1][0] == e.cfg.pinza.cerrada]
    assert len(cierres) == tomas


def test_almacen_se_agota(tmp_path):
    e, _ = estrategia(1, tmp_path)
    for _ in range(4):
        assert e.cambiar(PoseDock(0, 0, 0), None).ok
    r = e.cambiar(PoseDock(0, 0, 0), None)
    assert not r.ok and "vacío" in (r.error or "")


@pytest.mark.parametrize("n,trae,limite", [(1, None, 8.0), (2, "A", 15.0), (4, "C", 8.0)])
def test_tiempo_estimado_del_cambio(tmp_path, n, trae, limite):
    """Estimación con el brazo simulado (200 mm/s a velocidad 100, sin contar la pinza).

    E1 y E4 caben en el pit de 10 s; E2 y E3 hacen dos tomas y quedan por encima. Es una
    alerta: hay que medirlo en el brazo real con herramientas/probar_brazo.py --ciclo.
    """
    e, brazo = estrategia(n, tmp_path)
    e.dormir = brazo._esperar
    e.cambiar(PoseDock(0, 0, 0), trae)
    assert brazo.t_sim < limite


def supervisor(tmp_path, n=2):
    e, brazo = estrategia(n, tmp_path)
    freno = BrazoConFreno(brazo, e.cfg.caja_mm)
    e.brazo = freno
    return SupervisorEstacion(ConfigSupervisor(n), e, freno, EjecutorInmediato()), brazo


def solicitud(equipo=7, dx=0.01, dy=0.0, dth=2.0, dock=2, pieza="A"):
    return {"v": 1, "ts": 0, "equipo": equipo, "dock": dock,
            "pose": {"dx": dx, "dy": dy, "dth": dth}, "pieza_trae": pieza}


def resultados(pubs):
    return [m for (t, m, *_) in pubs if t.endswith("/resultado")]


def test_supervisor_flujo_completo(tmp_path):
    s, _ = supervisor(tmp_path)
    assert s.estado == LIBRE
    s.recibir(0, "granprix/carrera/estado", {"fase": "carrera", "equipos": [7]})
    s.paso(0.1)
    assert s.estado == ESPERANDO
    s.recibir(1, "granprix/estacion/2/solicitud", solicitud())
    assert s.estado == CAMBIANDO
    pubs = s.paso(1.1)
    r = resultados(pubs)
    assert r and r[0]["ok"] and r[0]["pieza_dejo"] == "B" and r[0]["equipo"] == 7
    assert s.estado == LISTA
    s.paso(5)
    assert s.estado == ESPERANDO


@pytest.mark.parametrize(
    "msg,motivo",
    [
        (solicitud(equipo=3), "turno"),
        (solicitud(dx=0.05), "tolerancia"),
        (solicitud(dth=7), "tolerancia"),
        (solicitud(dock=3), "dock"),
    ],
)
def test_supervisor_rechaza(tmp_path, msg, motivo):
    s, _ = supervisor(tmp_path)
    s.recibir(0, "granprix/carrera/estado", {"fase": "carrera", "equipos": [7]})
    s.paso(0.1)
    s.recibir(1, "granprix/estacion/2/solicitud", msg)
    r = resultados(s.paso(1.1))
    assert r and not r[0]["ok"] and motivo in r[0]["motivo"]


def test_turno_de_estacion_manda(tmp_path):
    s, _ = supervisor(tmp_path)
    s.recibir(0, "granprix/carrera/estado", {"fase": "carrera", "equipos": [7, 8]})
    s.recibir(0, "granprix/estacion/2/turno", {"equipo": 8})
    s.paso(0.1)
    s.recibir(1, "granprix/estacion/2/solicitud", solicitud(equipo=7))
    assert "turno" in resultados(s.paso(1.1))[0]["motivo"]


def test_bandera_roja_congela(tmp_path):
    s, brazo = supervisor(tmp_path)
    s.recibir(0, "granprix/carrera/estado", {"fase": "carrera", "equipos": [7]})
    s.recibir(0.5, "granprix/carrera/bandera", {"bandera": "roja"})
    assert s.freno.congelado and ("detener", ()) in brazo.ordenes
    s.paso(1)
    assert s.estado == LIBRE
    s.recibir(2, "granprix/carrera/bandera", {"bandera": "verde"})
    s.paso(2.1)
    assert s.estado == ESPERANDO and not s.freno.congelado


def test_caja_de_trabajo(tmp_path):
    brazo = BrazoSimulado()
    freno = BrazoConFreno(brazo, {"z": (0, 400)})
    with pytest.raises(ValueError):
        freno.mover_coords([100, 0, -50, 0, 0, 0], 50)
