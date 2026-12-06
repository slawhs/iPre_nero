#!/usr/bin/env bash
# Usar: source ./entorno_piramide.sh [ruta_al_entorno_virtual]
# Ejecutar en una terminal nueva, sin otro workspace de ROS cargado.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo 'Usar: source ./entorno_piramide.sh [ruta_al_entorno_virtual]' >&2
    exit 1
fi

_cargar_entorno_piramide() {
    local raiz venv
    raiz="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return 1
    venv="${1:-${MUJOCO_VENV:-$HOME/mujoco-env}}"
    if [[ ! -f "$raiz/src/grupo2_pkg/grupo2_pkg/armar_piramide_cinta.py" ]]; then
        echo 'No se encontro el codigo de la piramide. Dejar este script en la raiz de iPre_nero.' >&2
        return 1
    fi
    if [[ ! -f "$venv/bin/activate" || ! -f /opt/ros/jazzy/setup.bash ]]; then
        echo "Falta ROS 2 Jazzy o el entorno virtual: $venv" >&2
        return 1
    fi
    cd -- "$raiz" || return 1
    source "$venv/bin/activate" || return 1
    source /opt/ros/jazzy/setup.bash || return 1
    export PYTHONPATH="$venv/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
    export PYTHONPATH="/usr/lib/python3/dist-packages:$PYTHONPATH"
    if [[ -f "$raiz/install/setup.bash" ]]; then
        source "$raiz/install/setup.bash" || return 1
    else
        echo 'Workspace aun sin compilar: seguir el paso de compilacion del README.'
    fi
    export ROS_DOMAIN_ID="${PIRAMIDE_ROS_DOMAIN_ID:-42}"
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export NERO_MUJOCO_DIR="$raiz/src/mujoco/agilex_arm/agilex_nero"
    echo "Entorno piramide: ROS_DOMAIN_ID=$ROS_DOMAIN_ID | $raiz"
}
_cargar_entorno_piramide "$@"
