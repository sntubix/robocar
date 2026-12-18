#!/bin/sh

set -e
OSRM_ENABLE=0
OSRM_CONT=europe
OSRM_MAP=luxembourg-latest
OSRM_MAP_DIR="${PWD}/src/robocar/maps/osrm/${OSRM_CONT}"

if [ "${OSRM_ENABLE}" -eq 1 ]; then
    # download and process OSRM map
    if [ ! -f "${OSRM_MAP_DIR}/${OSRM_MAP}.osm.pbf" ]; then
        mkdir -p "${OSRM_MAP_DIR}"
        wget -O "${OSRM_MAP_DIR}/${OSRM_MAP}.osm.pbf" \
                "http://download.geofabrik.de/${OSRM_CONT}/${OSRM_MAP}.osm.pbf"

        docker run --rm -t \
            -v "${OSRM_MAP_DIR}:/data" \
            ghcr.io/project-osrm/osrm-backend \
            osrm-extract -p /opt/car.lua "/data/${OSRM_MAP}.osm.pbf"

        docker run --rm -t \
            -v "${OSRM_MAP_DIR}:/data" \
            ghcr.io/project-osrm/osrm-backend \
            osrm-partition "/data/${OSRM_MAP}.osrm"

        docker run --rm -t \
            -v "${OSRM_MAP_DIR}:/data" \
            ghcr.io/project-osrm/osrm-backend \
            osrm-customize "/data/${OSRM_MAP}.osrm"
    fi

    # start OSRM
    docker run -d --rm \
        --name osrm \
        -p 6000:5000 \
        -v "${OSRM_MAP_DIR}:/data" \
        ghcr.io/project-osrm/osrm-backend osrm-routed --algorithm mld /data/${OSRM_MAP}.osrm
fi

# detect nvidia GPU
GPU_OPTION=""
if command -v nvidia-smi >/dev/null 2>&1 || [ -e /dev/nvidia0 ]; then
    GPU_OPTION="--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -v /etc/OpenCL/vendors/nvidia.icd:/etc/OpenCL/vendors/nvidia.icd:ro"
fi

docker run -it --rm \
    --name robocar \
    --network host \
    --privileged \
    -v /dev:/dev \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    -v ${XAUTHORITY}:${XAUTHORITY} \
    -e XAUTHORITY=${XAUTHORITY} \
    -e DISPLAY=${DISPLAY} \
    -v $(pwd):/ws \
    ${GPU_OPTION} \
    ubix/robocar

if [ "${OSRM_ENABLE}" -eq 1 ]; then
    docker stop osrm
fi
