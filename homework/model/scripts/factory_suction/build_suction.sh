#!/bin/bash
set -e
root="$HOME/Desktop/model"
exec >"$root/results/factory_suction_build.log" 2>&1
source /opt/ros/humble/setup.bash
cd "$root/scripts/factory_suction"
cmake -S . -B build
cmake --build build -j1
echo SUCTION_BUILD_OK
