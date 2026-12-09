"""Estimador de las escalas de distancia (cd) y de giro (ca).

Escala = lo real ÷ lo que dijo la odometría. Lo real sale de dos mediciones con el tag (al
salir del dock anterior y al llegar al siguiente); lo de la odometría, de lo que el ejecutor
contó durante el tramo. El ejecutor pide a la odometría `deseado / escala`, así que con la
escala bien estimada el carrito recorre lo deseado.

Filtro exponencial de paso α, con el cambio por actualización limitado y la escala acotada,
para que una medición mala no haga oscilar al carrito.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class EstimadorEscalas:
    cd: float = 1.0
    ca: float = 1.0
    alfa: float = 0.3
    paso_max: float = 0.05
    minimo: float = 0.6
    maximo: float = 1.5
    min_distancia: float = 0.5  # m de odometría para que el tramo cuente
    min_giro: float = math.radians(30)  # rad de odometría para que el giro cuente
    historial: list[dict[str, float]] = field(default_factory=list)

    def _filtrar(self, actual: float, observada: float) -> float:
        nuevo = (1 - self.alfa) * actual + self.alfa * observada
        nuevo = max(actual - self.paso_max, min(actual + self.paso_max, nuevo))
        return max(self.minimo, min(self.maximo, nuevo))

    def actualizar(
        self, dist_real: float, dist_odom: float, giro_real: float, giro_odom: float
    ) -> dict[str, float]:
        """Devuelve lo observado y las escalas nuevas. Ignora tramos demasiado cortos."""
        registro: dict[str, float] = {"cd_antes": self.cd, "ca_antes": self.ca}
        if abs(dist_odom) >= self.min_distancia and dist_real > 0:
            obs = dist_real / abs(dist_odom)
            registro["cd_obs"] = obs
            # Una observación absurda (tag confundido, carrito movido a mano) no se usa.
            if self.minimo <= obs <= self.maximo:
                self.cd = self._filtrar(self.cd, obs)
        if abs(giro_odom) >= self.min_giro and giro_real * giro_odom > 0:
            obs = giro_real / giro_odom
            registro["ca_obs"] = obs
            if self.minimo <= obs <= self.maximo:
                self.ca = self._filtrar(self.ca, obs)
        registro["cd"] = self.cd
        registro["ca"] = self.ca
        self.historial.append(registro)
        return registro
