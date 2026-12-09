"""Pruebas de punta a punta: carrito + 4 estaciones + Race Control mínimo, sin hardware.

Si el repositorio del curso está en vendor/granprix (o en GRANPRIX_VENDOR), además se validan
los mensajes con los modelos pydantic del contrato y las vueltas con el dominio de Race Control.
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

from simulador_carrera import RAIZ, correr  # noqa: E402

from granprix_carrito.nucleo.geometria import DOCKS, Pose2D  # noqa: E402
from granprix_carrito.nucleo.piloto import FALLA, FIN  # noqa: E402

VENDOR = Path(os.environ.get("GRANPRIX_VENDOR", RAIZ / "vendor" / "granprix"))
PC_RACE = VENDOR / "pc-race"


@pytest.fixture(scope="module")
def carrera(tmp_path_factory):
    return correr(tmp=tmp_path_factory.mktemp("alm"))


def test_cuatro_vueltas_limpias(carrera):
    p = carrera.piloto
    assert p.estado == FIN
    assert [v["valida"] for v in p.vueltas] == [True] * 4
    assert p.intervenciones == []
    assert carrera.t_final < 12 * 60


def test_acople_dentro_de_tolerancia(carrera):
    for f in carrera.piloto.pits:
        assert f["error_pos_despues"] <= 0.04 and f["error_ang_despues"] <= 6.0


def test_escalas_convergen(carrera):
    p = carrera.piloto
    assert p.escalas.cd == pytest.approx(carrera.mundo.s_dist, abs=0.015)
    assert p.escalas.ca == pytest.approx(1 / carrera.mundo.gyro_escala, abs=0.03)


def test_piezas_en_orden(carrera):
    assert [f["pieza"] for f in carrera.piloto.pits] == ["A", "B", "C", ""] * 4


def test_error_despues_menor_que_antes(carrera):
    """Rúbrica: el error tras el pit es menor que antes en al menos el 70 % de las paradas."""
    pits = carrera.piloto.pits[1:]  # la primera parada parte ya acoplada
    mejor = sum(f["error_pos_despues"] < f["error_pos_antes"] for f in pits)
    assert mejor / len(pits) >= 0.7


@pytest.mark.skipif(not (PC_RACE / "contrato").is_dir(), reason="sin vendor/granprix")
def test_mensajes_cumplen_el_contrato(carrera):
    sys.path.insert(0, str(PC_RACE))
    from contrato import modelos

    por_canal = {
        "solicitud": modelos.SolicitudMsg,
        "resultado": modelos.ResultadoMsg,
        "estado": modelos.EstadoEstacionMsg,
        "telemetria": modelos.TelemetriaMsg,
        "evento": modelos.EventoMsg,
        "vuelta": modelos.VueltaMsg,
    }
    vistos = set()
    for _t, topico, msg in carrera.bus.registro:
        if topico.startswith("granprix/carrera") or topico.endswith("/turno"):
            continue
        canal = topico.rsplit("/", 1)[-1]
        por_canal[canal].model_validate(msg)
        vistos.add(canal)
    assert vistos == set(por_canal)


@pytest.mark.skipif(not (PC_RACE / "src").is_dir(), reason="sin vendor/granprix")
def test_race_control_valida_las_vueltas(carrera):
    sys.path.insert(0, str(PC_RACE / "src"))
    from pc_race.dominio.pit import Pit, PoseDock
    from pc_race.dominio.vuelta import evaluar_vuelta

    solicitudes = {}
    pits = []
    for _t, topico, msg in carrera.bus.registro:
        partes = topico.split("/")
        if partes[1] != "estacion":
            continue
        n = int(partes[2])
        if partes[3] == "solicitud":
            solicitudes[n] = msg
        elif partes[3] == "resultado":
            s = solicitudes.get(n, {})
            pose = s.get("pose")
            pits.append(Pit(msg["equipo"], n, msg["ts"], msg["ok"], s.get("pieza_trae"),
                            msg.get("pieza_dejo"), msg.get("t_cambio"),
                            PoseDock(**pose) if pose else None, s.get("ts")))
    vueltas = [m for _t, tp, m in carrera.bus.registro if tp.endswith("/vuelta")]
    assert len(vueltas) == 4
    usados: set[int] = set()
    for v in vueltas:
        libres = [p for i, p in enumerate(pits) if i not in usados]
        r = evaluar_vuelta(equipo=v["equipo"], numero=v["numero"], t_inicio=v["t_inicio"],
                           t_fin=v["t_fin"], estaciones=v["estaciones"], pits=libres,
                           orden=(1, 2, 3, 4), tolerancia=1.0)
        assert r.valida, v
        for i, p in enumerate(pits):
            if i not in usados and p.ok and v["t_inicio"] - 1 <= p.ts_resultado <= v["t_fin"] + 1:
                usados.add(i)


def test_empujon_a_mitad_de_tramo(tmp_path):
    """Alguien empuja el carrito 8 cm y lo gira 10° en la recta: se corrige sin humanos."""
    hecho = {"listo": False}

    def empujar(t, piloto, mundo):
        if not hecho["listo"] and piloto.estado == "NAVEGANDO" and piloto.dock_objetivo == 3 \
                and t > 60:
            p = mundo.pose
            mundo.pose = Pose2D(p.x - 0.08, p.y, p.th + math.radians(10))
            hecho["listo"] = True

    r = correr(eventos=empujar, tmp=tmp_path)
    assert hecho["listo"]
    assert r.piloto.estado == FIN and r.piloto.intervenciones == []
    assert all(v["valida"] for v in r.piloto.vueltas)


def test_estacion_rechaza_y_el_carrito_reintenta(tmp_path):
    """La estrategia de E3 falla una vez: el carrito reintenta sin intervención."""
    import simulador_carrera as sim

    original = sim.EstrategiaGranPrix.cambiar
    fallas = {"n": 0}

    def cambiar(self, pose, pieza):
        if self.cfg.numero == 3 and fallas["n"] == 0:
            fallas["n"] += 1
            raise RuntimeError("la pinza no cerró")
        return original(self, pose, pieza)

    sim.EstrategiaGranPrix.cambiar = cambiar
    try:
        r = correr(tmp=tmp_path)
    finally:
        sim.EstrategiaGranPrix.cambiar = original
    p = r.piloto
    assert fallas["n"] == 1 and p.estado == FIN and p.intervenciones == []
    assert any(f["estacion"] == 3 and f["reintentos"] >= 1 for f in p.pits)


def test_bandera_roja_detiene_y_reanuda(tmp_path):
    estado = {"roja": None}

    def bandera(t, piloto, mundo):
        if 50 < t < 55:
            piloto.recibir_mqtt(t, "granprix/carrera/bandera", {"bandera": "roja"})
            if estado["roja"] is None:
                estado["roja"] = mundo.pose
        elif 55 <= t < 55.1:
            assert mundo.pose.distancia(estado["roja"]) < 0.02  # se quedó quieto
            piloto.recibir_mqtt(t, "granprix/carrera/bandera", {"bandera": "verde"})

    r = correr(eventos=bandera, tmp=tmp_path)
    assert r.piloto.estado == FIN and r.piloto.intervenciones == []


def test_sin_broker_se_detiene_en_1_5_s(tmp_path):
    medidas = {}

    def cortar(t, piloto, mundo):
        if 40 <= t < 45:
            piloto.recibir_enlace(t, False)
            piloto.t_enlace = min(piloto.t_enlace, 40.0)
            if t >= 41.5 and "pose" not in medidas:
                medidas["pose"] = mundo.pose
            if t >= 44.9:
                medidas["final"] = mundo.pose

    r = correr(eventos=cortar, tmp=tmp_path)
    assert medidas["final"].distancia(medidas["pose"]) < 0.005
    assert r.piloto.estado == FIN


def test_falla_y_reset_cuentan_una_intervencion(tmp_path):
    """Se tapa el tag de E2: el carrito agota los reintentos y queda en FALLA. Un humano lo
    pone en la cruz y pulsa Reset en el tablero: cuenta 1 intervención y la carrera sigue."""
    import simulador_carrera as sim

    original = sim.SensorTag.medir
    estado = {"tapado": True, "falla": False}

    def medir(self, pose):
        salida = original(self, pose)
        return [x for x in salida if not (estado["tapado"] and x[0] == 2)]

    def humano(t, piloto, mundo):
        if piloto.estado == FALLA and not estado["falla"]:
            estado["falla"] = True
            estado["tapado"] = False
            mundo.pose = DOCKS[2].componer(Pose2D(0.01, 0.0, 0.0))
            piloto.recibir_orden(t, {"accion": "reset", "dock": 2})

    sim.SensorTag.medir = medir
    try:
        r = correr(eventos=humano, tmp=tmp_path)
    finally:
        sim.SensorTag.medir = original
    p = r.piloto
    assert estado["falla"] and p.estado == FIN
    assert len(p.intervenciones) == 1 and p.intervenciones[0]["tipo"] == "web"
    eventos = [m for _t, tp, m in r.bus.registro
               if tp.endswith("/evento") and m["tipo"] == "intervencion"]
    assert len(eventos) == 1 and eventos[0]["subtipo"] == "web"


@pytest.mark.lento
def test_con_vision_real(tmp_path):
    """Renderiza el tag en cada cuadro y lo mide con la misma visión que corre en el Pi5."""
    r = correr(vision_real=True, tmp=tmp_path)
    assert r.piloto.estado == FIN and r.piloto.intervenciones == []
    assert sum(v["valida"] for v in r.piloto.vueltas) == 4
