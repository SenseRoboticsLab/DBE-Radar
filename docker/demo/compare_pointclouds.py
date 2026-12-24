#!/usr/bin/env python3
"""Compare regenerated DBE point clouds with the CaponQR bags of the authors.

The clouds are turned into a bag with the authors' tools/generate_bag.py and
its radar and IMU messages are compared with bags/Filter-RIO/CaponQR.
Exit code 0 when >= 99 % of the frames have the same number of points and no
coordinate differs by more than 1 cm.
usage: compare_pointclouds.py <sequence> <clouds dir> <bags dir> <data dir>
"""
import os
import subprocess
import sys
import tempfile

import numpy as np
import rosbag


def read(path):
    clouds, imu = [], []
    with rosbag.Bag(path) as bag:
        for topic, msg, _ in bag.read_messages(["/radar/pcl", "/imu"]):
            stamp = msg.header.stamp.to_nsec()
            if topic == "/imu":
                acc, gyr = msg.linear_acceleration, msg.angular_velocity
                imu.append([stamp, acc.x, acc.y, acc.z, gyr.x, gyr.y, gyr.z])
            else:
                data = np.frombuffer(msg.data, np.float32).reshape(-1, 6)
                clouds.append((stamp, data))
    return clouds, np.array(imu)


def main():
    seq, cloud_dir, bags, data = sys.argv[1:5]
    with tempfile.TemporaryDirectory() as tmp:
        os.makedirs(os.path.join(tmp, seq))
        os.symlink(os.path.abspath(cloud_dir), os.path.join(tmp, seq, "radar"))
        os.symlink(os.path.join(data, seq, "imu"), os.path.join(tmp, seq, "imu"))
        subprocess.run(
            [sys.executable, "/opt/DBE-Radar/tools/generate_bag.py", "-d", seq,
             "--base-dir", tmp, "--radar-dir", "radar", "--output-dir", tmp],
            check=True)
        ours, imu = read(os.path.join(tmp, seq + ".bag"))
    theirs, imu_ref = read(
        os.path.join(bags, "Filter-RIO", "CaponQR", seq + ".bag"))
    same_count = identical = 0
    worst = worst_doppler = shift = 0.0
    for (stamp, new), (stamp_ref, ref) in zip(ours, theirs):
        shift = max(shift, abs(stamp - stamp_ref) * 1e-9)
        if len(new) != len(ref):
            continue
        same_count += 1
        identical += bool(np.array_equal(new, ref))
        worst = max(worst, float(np.abs(new[:, :3] - ref[:, :3]).max()))
        worst_doppler = max(worst_doppler, float(np.abs(new[:, 5] - ref[:, 5]).max()))
    total = len(theirs)
    imu_ok = imu.shape == imu_ref.shape and bool(np.array_equal(imu, imu_ref))
    print("[pcl] %s: %d frames here, %d in the authors' bag; same point count in "
          "%d (%.2f %%), bitwise identical %d; max difference %.2e m, %.2e m/s; "
          "max stamp difference %.1e s; IMU messages identical: %s"
          % (seq, len(ours), total, same_count, 100.0 * same_count / total,
             identical, worst, worst_doppler, shift, imu_ok), flush=True)
    good = (len(ours) == total and same_count >= 0.99 * total and worst < 0.01)
    sys.exit(0 if good else 1)


if __name__ == "__main__":
    main()
