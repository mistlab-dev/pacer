#!/bin/bash
# test/build.sh — 在宿主机上编译并运行所有单元测试
# 依赖: gcc, make, cmake

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PACER_DIR="$(dirname "$SCRIPT_DIR")"

echo "=== PACER Unit Tests ==="
echo ""

# PID
echo "--- Compile PID ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_pid.c" \
    "$PACER_DIR/src/ctrl/pid.c" \
    -lm -o "$SCRIPT_DIR/test_pid"

echo "--- Run PID ---"
"$SCRIPT_DIR/test_pid" || exit 1
echo ""

# Mixer
echo "--- Compile Mixer ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_mixer.c" \
    "$PACER_DIR/src/ctrl/quad_mixer.c" \
    -lm -o "$SCRIPT_DIR/test_mixer"

echo "--- Run Mixer ---"
"$SCRIPT_DIR/test_mixer" || exit 1
echo ""

# Protocol
echo "--- Compile Protocol ---"
gcc -I"$PACER_DIR/tools/espnow-remote" \
    "$SCRIPT_DIR/test_protocol.c" \
    -lm -o "$SCRIPT_DIR/test_protocol"

echo "--- Run Protocol ---"
"$SCRIPT_DIR/test_protocol" || exit 1
echo ""

# Filter
echo "--- Compile Filter ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_filter.c" \
    "$PACER_DIR/src/filter/filter.c" \
    -lm -o "$SCRIPT_DIR/test_filter"

echo "--- Run Filter ---"
"$SCRIPT_DIR/test_filter" || exit 1

echo ""

# Attitude
echo "--- Compile Attitude ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_attitude.c" \
    "$PACER_DIR/src/ctrl/attitude.c" \
    "$PACER_DIR/src/ctrl/pid.c" \
    -lm -o "$SCRIPT_DIR/test_attitude"

echo "--- Run Attitude ---"
"$SCRIPT_DIR/test_attitude" || exit 1
echo ""

# Integration
echo "--- Compile Integration ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_integration.c" \
    "$PACER_DIR/src/filter/filter.c" \
    "$PACER_DIR/src/ctrl/pid.c" \
    "$PACER_DIR/src/ctrl/attitude.c" \
    "$PACER_DIR/src/ctrl/quad_mixer.c" \
    -lm -o "$SCRIPT_DIR/test_integration"

echo "--- Run Integration ---"
"$SCRIPT_DIR/test_integration" || exit 1
echo ""

# Flight Data
echo "--- Compile Flight Data ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_flight_data.c" \
    "$PACER_DIR/src/filter/filter.c" \
    "$PACER_DIR/src/ctrl/pid.c" \
    "$PACER_DIR/src/ctrl/attitude.c" \
    "$PACER_DIR/src/ctrl/quad_mixer.c" \
    -lm -o "$SCRIPT_DIR/test_flight_data"

echo "--- Run Flight Data ---"
"$SCRIPT_DIR/test_flight_data" || exit 1
echo ""

# Telemetry

echo "--- Compile Telemetry ---"
gcc -I"$PACER_DIR/include" \
    "$SCRIPT_DIR/test_telemetry.c" \
    "$PACER_DIR/src/telemetry/telemetry.c" \
    -lm -o "$SCRIPT_DIR/test_telemetry"

echo "--- Run Telemetry ---"
"$SCRIPT_DIR/test_telemetry" || exit 1
echo ""

echo "=== ALL TESTS PASSED ==="

# 清理
rm -f "$SCRIPT_DIR/test_pid" "$SCRIPT_DIR/test_mixer" \
      "$SCRIPT_DIR/test_protocol" "$SCRIPT_DIR/test_filter" \
      "$SCRIPT_DIR/test_attitude" "$SCRIPT_DIR/test_integration" \
      "$SCRIPT_DIR/test_flight_data" \
      "$SCRIPT_DIR/test_telemetry"
