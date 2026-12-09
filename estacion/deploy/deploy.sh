#!/usr/bin/env bash
# Copia estacion/ a las 4 Jetson y reinicia el servicio app-equipo.
#
#   ./deploy/deploy.sh                 # las 4 estaciones (.21 a .24)
#   ./deploy/deploy.sh 192.168.50.22   # solo una
#
# Requisitos en cada Jetson (una sola vez): usuario con clave SSH del equipo, /opt/granprix
# con permiso de escritura, el servicio instalado y /etc/granprix/estacion.env con su número:
#   sudo cp deploy/app-equipo.service /etc/systemd/system/ && sudo systemctl enable app-equipo
#
# El documento 04 del curso dice que en la carrera el despliegue lo hace Race Control por SSH;
# este script es para probar en el laboratorio.
set -euo pipefail
cd "$(dirname "$0")/.."
USUARIO="${GRANPRIX_SSH_USUARIO:-jetson}"
HOSTS=("$@")
[ ${#HOSTS[@]} -eq 0 ] && HOSTS=(192.168.50.21 192.168.50.22 192.168.50.23 192.168.50.24)

for h in "${HOSTS[@]}"; do
  echo "== $h"
  rsync -az --delete --exclude '__pycache__' --exclude '.pytest_cache' --exclude tests \
    ./ "$USUARIO@$h:/opt/granprix/app_equipo.nuevo/"
  ssh "$USUARIO@$h" 'set -e
    cd /opt/granprix
    rm -rf app_equipo.anterior
    [ -d app_equipo ] && mv app_equipo app_equipo.anterior
    mv app_equipo.nuevo app_equipo
    sudo systemctl restart app-equipo
    sleep 3
    if ! systemctl is-active --quiet app-equipo; then
      echo "no arrancó: vuelvo a la versión anterior"
      rm -rf app_equipo && mv app_equipo.anterior app_equipo
      sudo systemctl restart app-equipo
      exit 1
    fi
    journalctl -u app-equipo -n 5 --no-pager'
done
echo "listo"
