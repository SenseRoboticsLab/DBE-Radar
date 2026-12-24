#!/usr/bin/env python3
"""Run the authors' Capon beamforming on every raw ADC frame of a sequence.

Same call as Record._process_radar() in core/record.py makes for
"coloradar.py --dataset X --scradar --raw -bfpcl --pointcloud --save-to Y",
without the 8000 x 8000 pixel Tk figure that function opens for every frame and
with a chosen number of workers. Run from a folder that contains dataset/.
"""
import argparse
import json
import multiprocessing
import os
import shutil
import sys
import time

import matplotlib
import numpy as np

matplotlib.use("Agg")
sys.path.insert(0, os.environ.get("DBE_DIR", "/opt/DBE-Radar"))
from core.dataset import Coloradar  # noqa: E402

STATE = {}


def start(codename, out):
    STATE["record"] = Coloradar().getRecord(codename, 0)
    STATE["out"] = out


def process(index):
    record = STATE["record"]
    record.index = index
    record.load("scradar")
    pcl = record.scradar.showPointcloudFromRawBF(show=False, novisible=True)
    if pcl is None:
        return index, 0
    name = "radar_pointcloud_%d.bin" % index
    pcl.astype(np.float32).tofile(os.path.join(STATE["out"], name))
    return index, len(pcl)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence")
    parser.add_argument("out")
    parser.add_argument("--workers", type=int, default=2)
    args = parser.parse_args()
    with open("dataset/dataset.json") as handle:
        folders = json.load(handle)["datastore"]["folders"]
    codename = [f["codename"] for f in folders if f["path"] == args.sequence][0]
    raw = os.path.join("dataset", args.sequence, "single_chip/adc_samples")
    frames = len(os.listdir(os.path.join(raw, "data")))
    out = os.path.join(args.out, args.sequence, "data")
    os.makedirs(out, exist_ok=True)
    begin = time.time()
    points = 0
    with multiprocessing.Pool(args.workers, start, (codename, out)) as pool:
        for done, (_, count) in enumerate(
                pool.imap_unordered(process, range(frames), chunksize=4), 1):
            points += count
            if done % 200 == 0:
                print("  %s %d/%d frames, %.0f s"
                      % (args.sequence, done, frames, time.time() - begin),
                      flush=True)
    shutil.copy(os.path.join(raw, "timestamps.txt"), os.path.dirname(out))
    print("[pcl] %s: %d frames, %d points, %.0f s"
          % (args.sequence, frames, points, time.time() - begin), flush=True)


if __name__ == "__main__":
    main()
