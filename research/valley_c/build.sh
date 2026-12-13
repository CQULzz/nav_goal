#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
: "${NAV_GOAL:?Set NAV_GOAL to the nav_goal checkout}"
: "${TRIAL:=$PWD/build}"
mkdir -p "$TRIAL"
cmake -S "$NAV_GOAL" -B "$TRIAL/core" -DCMAKE_BUILD_TYPE=Release
cmake --build "$TRIAL/core" --target nav_goal -j2
g++ -Wall -Wextra -std=c++17 -O2 -I"$NAV_GOAL/include" bridge.cpp "$TRIAL/core/libnav_goal.a" -o "$TRIAL/bridge"
