#!/bin/bash
# Render a labelled YOLO dataset from the aqaba_small assets in headless Gazebo.
#
#   ./run_datagen.sh [--out DIR] [--scenes N] [--shots N] [--seed N] [--shadow-share 0..100]
#                    [--low-share 0..1] [--tag NAME]
#
# --low-share: fraction of shots 0.15-8 m up (default 0.2). --tag prefixes the
# file names so a top-up run adds to an existing dataset instead of overwriting.
#
# Runs the px4-harmonic-sim image on its own GZ_PARTITION, so a live sim is not
# disturbed (it does share the GPU). Part of the scenes render with shadows on,
# the rest with shadows off, because the live sim can run either way.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MULTIDRONE="$(cd "$HERE/.." && pwd)"
OUT="${HOME}/.local/share/catswarm/yolo_dataset"
SCENES=1000
SHOTS=4
SEED=0
SHADOW_SHARE=60
LOW_SHARE=0.2
TAG=""
IMAGE="${CATSWARM_HARMONIC_IMAGE:-px4-harmonic-sim:latest}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --out) OUT="$2"; shift 2 ;;
        --scenes) SCENES="$2"; shift 2 ;;
        --shots) SHOTS="$2"; shift 2 ;;
        --seed) SEED="$2"; shift 2 ;;
        --shadow-share) SHADOW_SHARE="$2"; shift 2 ;;
        --low-share) LOW_SHARE="$2"; shift 2 ;;
        --tag) TAG="${2}_"; shift 2 ;;
        -h|--help) sed -n 2,13p "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 1 ;;
    esac
done

mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
SHADOW_SCENES=$(( SCENES * SHADOW_SHARE / 100 ))
PLAIN_SCENES=$(( SCENES - SHADOW_SCENES ))

# shellcheck source=../docker_sim_gpu_args.sh
source "$MULTIDRONE/docker_sim_gpu_args.sh"
CATSWARM_SIM_GPU="${CATSWARM_SIM_GPU:-on}" catswarm_append_docker_gpu

run_pass() { # name scenes seed shadows(0|1)
    local name="$1" scenes="$2" seed="$3" shadows="$4" flag=""
    [ "$scenes" -gt 0 ] || return 0
    [ "$shadows" = "1" ] || flag="--no-shadows"
    echo "datagen pass '$name': scenes=$scenes shots=$SHOTS shadows=$shadows -> $OUT"
    docker run --rm --net=host \
        "${CATSWARM_DOCKER_GPU_RUN_ARGS[@]}" "${CATSWARM_DOCKER_GPU_ENV[@]}" \
        --user "$(id -u):$(id -g)" \
        --env HOME=/tmp/home \
        --env GZ_IP=127.0.0.1 \
        --env GZ_PARTITION="yolo_datagen_$$" \
        --env GZ_SIM_RESOURCE_PATH=/catswarm/multidrone/harmonic/worlds/models \
        --volume "$MULTIDRONE:/catswarm/multidrone:ro" \
        --volume "$OUT:/data" \
        --name "yolo-datagen-$$" \
        --entrypoint bash "$IMAGE" -c "
            set -e; mkdir -p /tmp/home
            python3 /catswarm/multidrone/yolo_train/datagen.py world --out /tmp/datagen.sdf $flag
            gz sim -s -r --headless-rendering /tmp/datagen.sdf > /tmp/gz.log 2>&1 &
            GZ=\$!
            python3 /catswarm/multidrone/yolo_train/datagen.py capture --out /data \
                --scenes $scenes --shots $SHOTS --seed $seed --prefix ${TAG}${name}_ --low-share $LOW_SHARE $flag \
                --yaml-root '$OUT' || { tail -n 40 /tmp/gz.log; kill \$GZ; exit 1; }
            kill \$GZ"
}

run_pass shadow "$SHADOW_SCENES" "$SEED" 1
run_pass plain "$PLAIN_SCENES" "$(( SEED + 1 ))" 0
echo "dataset: $OUT/data.yaml"
