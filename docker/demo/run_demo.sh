#!/bin/bash
# Table III from the bundled bags. RUNS repeats every case, RADAR_DELAY is
# the delivery delay of the scans to the graph odometry [s],
# ODOMETRY (EKF or Graph) selects one odometry, SEQUENCES (outdoors0, aspen11,
# army2, hallways0, separated by spaces) some of the sequences,
# ZERO_VELOCITY=1 keeps the zero-velocity handling that the published files
# leave on and the README says was not used, LIMIT is the time limit [s].
set -eo pipefail
exec timeout "${LIMIT:-3500}" python3 /demo/run_odometry.py \
    --bags "${BAGS:-/opt/DBE-Radar/bags}" --out "$OUT_DIR" \
    --runs "${RUNS:-1}" --radar-delay "${RADAR_DELAY:-0.02}" \
    ${ZERO_VELOCITY:+--zero-velocity} ${ODOMETRY:+--odometry "$ODOMETRY"} \
    ${SEQUENCES:+--sequences $SEQUENCES}
