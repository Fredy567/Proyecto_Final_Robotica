from glob import glob

from setuptools import find_packages, setup

paquete = "granprix_carrito"

setup(
    name=paquete,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + paquete]),
        ("share/" + paquete, ["package.xml"]),
        ("share/" + paquete + "/launch", glob("launch/*.py")),
        ("share/" + paquete + "/config", glob("config/*.yaml")),
        ("share/" + paquete + "/web", glob("granprix_carrito/web/*.html")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Equipo NN",
    description="Carrito semiautónomo del GranPrix Delivery",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "piloto = granprix_carrito.nodos.piloto_nodo:main",
            "camara_apriltag = granprix_carrito.nodos.camara_nodo:main",
            "puente_mqtt = granprix_carrito.nodos.puente_nodo:main",
            "grabador = granprix_carrito.nodos.grabador_nodo:main",
            "diagnostico = granprix_carrito.nodos.diagnostico:main",
        ],
    },
)
