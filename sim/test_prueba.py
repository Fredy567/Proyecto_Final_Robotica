"""La prueba de acople y la de tramo, contra el mundo simulado.

Las lecturas del tag imitan lo que vimos en el carro real: posición buena, giro con ruido de
unos 3° y sesgo hacia el borde de la imagen.
"""

import math
import random
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

from simulador_carrera import Mundo, lecturas_ruidosas  # noqa: E402

from granprix_carrito.nucleo.geometria import DOCKS, Pose2D  # noqa: E402
from granprix_carrito.nucleo.piloto import ConfigPiloto  # noqa: E402
from granprix_carrito.nucleo.prueba import PruebaMovimiento  # noqa: E402


def correr(prueba, inicio, semilla=3, t_max=90.0):
    mundo = Mundo(DOCKS[4].componer(inicio), rng=random.Random(semilla))
    rng = random.Random(semilla + 1)
    tags, t, dt, v, w, rumbo, t_tag = [], 0.0, 0.05, 0.0, 0.0, 0.0, 0.0
    while t < t_max and not prueba.terminado:
        t += dt
        mundo.mover(v, w, dt)
        rumbo += mundo.wz * dt
        if t - t_tag >= 1 / 15:
            t_tag = t
            tags.extend(lecturas_ruidosas(mundo.pose, rng, t))
        v, w = prueba.paso(t, mundo.odom, rumbo, dt, tags[-40:])
    return mundo


INICIOS = [Pose2D(-0.25, -0.123, math.radians(12)),   # como la prueba real que falló
           Pose2D(-0.20, 0.05, math.radians(-8)),
           Pose2D(-0.25, 0.0, math.radians(5)),
           Pose2D(-0.05, -0.05, math.radians(-5))]


@pytest.mark.parametrize("semilla", [1, 2, 3])
@pytest.mark.parametrize("inicio", INICIOS)
def test_acople_con_giro_ruidoso(inicio, semilla):
    p = PruebaMovimiento(ConfigPiloto(), modo="acople", dock=4)
    m = correr(p, inicio, semilla)
    real = Pose2D(*[0, 0, 0])
    from granprix_carrito.nucleo.geometria import dock_desde_global
    real = dock_desde_global(4, m.pose)
    assert p.terminado and "ACOPLADO" in p.log[-1], p.log
    assert real.error_pos <= 0.04 and abs(real.dth) <= 6, (real, p.log)
    assert p.resultado["intentos"] <= 2, p.log


def test_tramo_informa_lo_que_cuenta_la_odometria():
    p = PruebaMovimiento(ConfigPiloto(), modo="tramo", distancia=0.5, giro_deg=90)
    m = correr(p, Pose2D(-1.0, 0, 0))
    assert p.resultado["dist_odom"] == pytest.approx(0.5, abs=0.01)
    real = m.pose.distancia(DOCKS[4].componer(Pose2D(-1.0, 0, 0)))
    assert real == pytest.approx(0.5 * m.s_dist, abs=0.02)
