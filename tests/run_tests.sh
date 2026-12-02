#!/bin/sh
# Host-side unit tests for the firmware logic (no ESP32 needed). Requires g++ (C++17).
set -e
cd "$(dirname "$0")"
mkdir -p build
CXX="g++ -std=c++17 -O1 -Wall -Istubs -include esphome_log.h"
for t in reenable_test stager_test allow_test ctl_allow_test lockout_test; do
  $CXX -o build/$t $t.cpp -lpthread
  ./build/$t
done
$CXX -c -o build/glue_check.o glue_check.cpp     # compile-only check of the YAML glue code
$CXX -o build/node_sim node_sim.cpp -lpthread    # network-layer simulator (used with tools/fake_air_handler.py)
echo "All tests passed."
