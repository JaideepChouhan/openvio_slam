#!/usr/bin/env bash
# Run in a Jazzy environment. No physical serial port, camera or live launch.
set -eo pipefail
cd "$(dirname "$0")/.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
python3 tools/diagnostics/check_links.py
python3 -m pytest -q
node tests/integration/phone_fps.js

tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
compile_and_run() {
    local name=$1
    shift
    g++ -std=c++11 -Wall -Wextra -Werror -Itests/integration/fake_avr \
        "$@" "tests/integration/$name.cpp" -o "$tmp/$name"
    "$tmp/$name"
}
compile_and_run mpu_guard
compile_and_run uno_recovery
compile_and_run uno_recovery -DOPENVIO_AD0_TEST
echo 'Firmware simulations passed'
