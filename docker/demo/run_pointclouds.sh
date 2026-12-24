#!/bin/bash
# DBE point clouds from the raw ADC data in /data, one or more complete
# sequences (SEQUENCES, default all four), then the comparison with the bags
# published by the authors and the authors' tools/generate_bag.py.
set -eo pipefail
SEQUENCES=${SEQUENCES:-"12_21_2020_ec_hallways_run0 2_28_2021_outdoors_run0 2_24_2021_aspen_run11 2_23_2021_edgar_army_run2"}
work=$(mktemp -d)
mkdir -p "$work/dataset"
cp /opt/DBE-Radar/dataset/dataset.json "$work/dataset/"
for item in "${DATA_DIR:-/data}"/*; do ln -s "$item" "$work/dataset/"; done
cd "$work"
status=0
for seq in $SEQUENCES; do
    /opt/dbe/bin/python /demo/make_pointclouds.py "$seq" "$OUT_DIR/clouds" \
        --workers "${WORKERS:-2}"
    python3 /demo/compare_pointclouds.py "$seq" "$OUT_DIR/clouds/$seq" \
        /opt/DBE-Radar/bags "${DATA_DIR:-/data}" || status=1
done
[ $status = 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $status
