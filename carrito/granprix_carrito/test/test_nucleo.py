import math

import pytest

from granprix_carrito.nucleo.calibracion import EstimadorEscalas
from granprix_carrito.nucleo.geometria import (
    DOCKS,
    Avance,
    Giro,
    Pose2D,
    PoseDock,
    dock_desde_global,
    global_desde_dock,
    plan_tramo,
)
from granprix_carrito.nucleo.vision_tag import (
    DetectorTags,
    MontajeDock,
    ParamsCamara,
    VisionDock,
    renderizar_escena,
)


def test_componer_e_inversa():
    a = Pose2D(1.0, 2.0, 0.7)
    b = Pose2D(-0.3, 0.5, -1.2)
    r = a.componer(b).relativa_a(a)
    assert r.x == pytest.approx(b.x) and r.y == pytest.approx(b.y) and r.th == pytest.approx(b.th)


def test_recorrido_antihorario():
    # Cada tramo sale en el rumbo de llegada al dock siguiente.
    for n, m in ((1, 2), (2, 3), (3, 4), (4, 1)):
        a, b = DOCKS[n], DOCKS[m]
        assert math.atan2(b.y - a.y, b.x - a.x) == pytest.approx(b.th)


def test_plan_tramo_e1_a_e2():
    plan = plan_tramo(DOCKS[1], DOCKS[2])
    assert plan == [Giro(pytest.approx(math.pi / 2)), Avance(pytest.approx(2.0))]


def test_plan_con_reversa():
    plan = plan_tramo(Pose2D(0.05, 0.0, 0.0), Pose2D(), permitir_reversa=True)
    assert plan == [Avance(pytest.approx(-0.05))]


def test_dock_ida_y_vuelta():
    p = PoseDock(0.02, -0.01, 3.0)
    for n in DOCKS:
        q = dock_desde_global(n, global_desde_dock(n, p))
        assert (q.dx, q.dy, q.dth) == pytest.approx((p.dx, p.dy, p.dth))


def test_escalas_convergen():
    e = EstimadorEscalas()
    for _ in range(12):
        e.actualizar(2.0, 2.0 / 0.93, math.pi / 2, (math.pi / 2) / 1.06)
    assert e.cd == pytest.approx(0.93, abs=0.01)
    assert e.ca == pytest.approx(1.06, abs=0.01)


def test_escalas_ignoran_observacion_absurda():
    e = EstimadorEscalas()
    e.actualizar(0.2, 2.0, 0.0, 0.0)  # carrito movido a mano
    assert e.cd == 1.0


@pytest.mark.parametrize(
    "pose",
    [
        PoseDock(0.0, 0.0, 0.0),
        PoseDock(0.03, -0.02, 5.0),
        PoseDock(-0.04, 0.03, -8.0),
        PoseDock(0.06, 0.03, 10.0),
    ],
)
@pytest.mark.parametrize("inclinacion,yaw", [(0.0, 0.0), (12.0, 0.0), (5.0, -4.0)])
def test_vision_recupera_pose(pose, inclinacion, yaw):
    camara = ParamsCamara.desde_fov(640, 480, 70)
    montaje = MontajeDock(inclinacion_deg=inclinacion, yaw_deg=yaw)
    img = renderizar_escena(2, pose, montaje, camara)
    vision = VisionDock(camara, montaje, DetectorTags())
    medidas = vision.medir(img, {2})
    assert len(medidas) == 1
    m = medidas[0].pose
    assert m.dx == pytest.approx(pose.dx, abs=0.008)  # 1° de ruido ≈ 7 mm a 40 cm
    assert m.dy == pytest.approx(pose.dy, abs=0.012)
    assert m.dth == pytest.approx(pose.dth, abs=1.5)


def test_vision_ve_el_tag_al_llegar():
    """A 25 cm antes del dock el tag se ve; la pose es menos precisa pero sirve para acoplar."""
    camara = ParamsCamara.desde_fov(640, 480, 70)
    montaje = MontajeDock()
    pose = PoseDock(-0.25, 0.05, -12.0)
    medidas = VisionDock(camara, montaje, DetectorTags()).medir(
        renderizar_escena(3, pose, montaje, camara), {3}
    )
    assert len(medidas) == 1
    assert medidas[0].pose.dx == pytest.approx(pose.dx, abs=0.02)
    assert medidas[0].pose.dy == pytest.approx(pose.dy, abs=0.04)


def test_plan_acople_cerca_solo_endereza():
    """Caso real: a 2 cm de la cruz y torcido 7,9°. Antes planeaba girar +62° y −70°."""
    import math

    from granprix_carrito.nucleo.geometria import plan_acople

    plan = plan_acople(PoseDock(-0.007, -0.020, 7.9), tol_lateral=0.022, retroceso=0.18)
    assert plan == [Giro(pytest.approx(-math.radians(7.9))), Avance(pytest.approx(0.007))]


def test_offset_cruz_cero_no_cambia_nada():
    from granprix_carrito.nucleo.geometria import DOCKS
    from granprix_carrito.nucleo.piloto import ConfigPiloto, Piloto
    from granprix_carrito.nucleo.calibracion import EstimadorEscalas
    p = Piloto(ConfigPiloto(), EstimadorEscalas())
    for n in DOCKS:
        m = p._marco_tag(n)
        assert abs(m.x - DOCKS[n].x) < 1e-9 and abs(m.y - DOCKS[n].y) < 1e-9


def test_offset_cruz_corre_el_marco_del_tag():
    import math
    from granprix_carrito.nucleo.geometria import DOCKS
    from granprix_carrito.nucleo.piloto import ConfigPiloto, Piloto
    from granprix_carrito.nucleo.calibracion import EstimadorEscalas
    # E2 llega rumbo este: cruz 5 cm adelante y 3 cm a la izquierda del carro
    off = [0.0] * 12
    off[3], off[4] = 5.0, 3.0
    p = Piloto(ConfigPiloto(offset_cruz=off), EstimadorEscalas())
    m = p._marco_tag(2)
    assert abs(m.x - (DOCKS[2].x - 0.05)) < 1e-9
    assert abs(m.y - (DOCKS[2].y - 0.03)) < 1e-9
    # E1 sin offset sigue igual
    assert abs(p._marco_tag(1).x - DOCKS[1].x) < 1e-9
