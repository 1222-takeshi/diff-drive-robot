#!/bin/bash
set -e

if [ -n "$PICO_TCP_HOST" ] && [ -n "$PICO_TCP_PORT" ]; then
    socat PTY,link=${PICO_SERIAL_PORT:-/dev/ttyPICO},raw,echo=0 \
        TCP:${PICO_TCP_HOST}:${PICO_TCP_PORT} &
    sleep 1
    echo "Serial bridge: ${PICO_SERIAL_PORT:-/dev/ttyPICO} -> ${PICO_TCP_HOST}:${PICO_TCP_PORT}"
fi

source /opt/ros/jazzy/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi
exec "$@"
