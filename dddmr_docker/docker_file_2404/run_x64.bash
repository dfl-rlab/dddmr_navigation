#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RTPS_PROFILE="${SCRIPT_DIR}/../rtps_profile/rtps_shm_profile.xml"

xhost +local:docker

docker run -it \
    --privileged \
    --network=host \
    --ipc=host \
    --env="DISPLAY" \
    --env="QT_X11_NO_MITSHM=1" \
    --env="FASTRTPS_DEFAULT_PROFILES_FILE=/root/rtps_shm_profile.xml" \
    --env="RMW_FASTRTPS_USE_QOS_FROM_XML=1" \
    --volume="/tmp:/tmp" \
    --volume="/dev:/dev" \
    --volume="${RTPS_PROFILE}:/root/rtps_shm_profile.xml:ro" \
    --volume="${HOME}/dddmr_navigation:/root/dddmr_navigation" \
    --volume="${HOME}/dddmr_bags:/root/dddmr_bags" \
    --name="dddmr_jazzy" \
    dddmr:jazzy
