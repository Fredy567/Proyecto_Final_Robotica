#!/usr/bin/env python3
"""Calibra la cámara del carrito con un tablero de ajedrez y escribe fx, fy, cx, cy y distorsión
listos para pegar en config/carrito.yaml.

    python herramientas/calibrar_camara.py --camara 0 --esquinas 9x6 --cuadro-mm 25

Mueva el tablero por toda la imagen (cerca, lejos, inclinado). Toma una foto cada vez que lo ve
bien, hasta 25. Sin calibrar se usa `fov_h`, que da errores de algunos milímetros a 28 cm.
Detenga antes el nodo camara_apriltag: dos programas no pueden abrir la misma cámara.
"""

import argparse
import time

import cv2
import numpy as np


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--camara", default="0")
    p.add_argument("--esquinas", default="9x6", help="esquinas interiores, columnas x filas")
    p.add_argument("--cuadro-mm", type=float, default=25.0)
    p.add_argument("--fotos", type=int, default=25)
    p.add_argument("--ancho", type=int, default=640)
    p.add_argument("--alto", type=int, default=480)
    a = p.parse_args()
    cols, filas = (int(x) for x in a.esquinas.lower().split("x"))
    objeto = np.zeros((cols * filas, 3), np.float32)
    objeto[:, :2] = np.mgrid[0:cols, 0:filas].T.reshape(-1, 2) * a.cuadro_mm / 1000
    cap = cv2.VideoCapture(int(a.camara) if a.camara.isdigit() else a.camara)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.ancho)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.alto)
    pts_obj, pts_img, ultimo, gris = [], [], 0.0, None
    while len(pts_img) < a.fotos:
        ok, cuadro = cap.read()
        if not ok:
            raise SystemExit("no se pudo leer la cámara")
        gris = cv2.cvtColor(cuadro, cv2.COLOR_BGR2GRAY)
        ok, esq = cv2.findChessboardCorners(gris, (cols, filas))
        if ok and time.time() - ultimo > 1.0:
            esq = cv2.cornerSubPix(gris, esq, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
            pts_obj.append(objeto)
            pts_img.append(esq)
            ultimo = time.time()
            print(f"foto {len(pts_img)}/{a.fotos}")
    err, k, d, _, _ = cv2.calibrateCamera(pts_obj, pts_img, gris.shape[::-1], None, None)
    print(f"\nerror de reproyección: {err:.3f} px (bien si < 0.5)\n")
    for nombre, valor in (("fx", k[0, 0]), ("fy", k[1, 1]), ("cx", k[0, 2]), ("cy", k[1, 2])):
        print(f"    {nombre}: {valor:.2f}")
    print("    distorsion: [" + ", ".join(f"{v:.5f}" for v in d.ravel()[:5]) + "]")


if __name__ == "__main__":
    main()
