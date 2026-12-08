#!/usr/bin/env bash
# Build and run the lidar_sim container. The container is always named lidar_sim.
# `docker compose run` ignores container_name and would otherwise create
# lidar_sim-lidar_sim-run-<hash>, so -r passes --name.
set -euo pipefail

NAME=lidar_sim

usage() {
    echo "Usage: $0 [-b] [-r] [-e]"
    echo "  -b    Build the image"
    echo "  -r    Open a shell in a new ${NAME} container"
    echo "  -e    Open another shell in the running ${NAME} container"
    exit 1
}

if [[ $# -eq 0 ]]; then
    usage
fi

BUILD=false
RUN=false
EXEC=false
while getopts ":bre" opt; do
    case "${opt}" in
        b) BUILD=true ;;
        r) RUN=true ;;
        e) EXEC=true ;;
        *) usage ;;
    esac
done

if [[ "${BUILD}" == true ]]; then
    docker compose -f docker-compose.yaml build
fi

if [[ "${RUN}" == true ]]; then
    if [[ "$(docker inspect -f '{{.State.Running}}' "${NAME}" 2>/dev/null || true)" == "true" ]]; then
        echo "Container ${NAME} is already running. Use $0 -e for another shell." >&2
        exit 1
    fi
    docker rm -f "${NAME}" >/dev/null 2>&1 || true
    docker compose -f docker-compose.yaml run --rm --name "${NAME}" lidar_sim bash
fi

if [[ "${EXEC}" == true ]]; then
    if [[ "$(docker inspect -f '{{.State.Running}}' "${NAME}" 2>/dev/null || true)" != "true" ]]; then
        echo "No running container named ${NAME}. Start one with $0 -r." >&2
        exit 1
    fi
    docker exec -it "${NAME}" bash
fi
