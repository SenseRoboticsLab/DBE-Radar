#!/usr/bin/env python3
"""Table III of the paper: radar-inertial odometry on DBE and FFT point clouds.

Runs christopherdoer/rio (EKF) and ethz-asl/rio (Graph) with the authors'
launch and config files on their bags, records the estimated poses and
evaluates them against the ground truth inside the same bags, with the
alignment and error functions of rpg_trajectory_evaluation.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rosbag
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rio.msg import DopplerResidual
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(
    0, "/opt/rpg_trajectory_evaluation/src/rpg_trajectory_evaluation")
import align_utils  # noqa: E402
import compute_trajectory_errors as rpg_errors  # noqa: E402
import transformations as tfs  # noqa: E402

SEQUENCES = {
    "outdoors0": "2_28_2021_outdoors_run0",
    "aspen11": "2_24_2021_aspen_run11",
    "army2": "2_23_2021_edgar_army_run2",
    "hallways0": "12_21_2020_ec_hallways_run0",
}
CLOUDS = {"Ours": "CaponQR", "FFT": "FFT"}
# Table III: final drift XYZ, XY, Z [m], yaw [deg], APE translation RMSE [m]
PAPER = {
    ("outdoors0", "Graph", "Ours"): (5.658, 0.473, 5.638, 1.140, 1.807),
    ("outdoors0", "Graph", "FFT"): (6.087, 1.327, 5.940, 0.984, 2.377),
    ("outdoors0", "EKF", "Ours"): (1.513, 0.542, 1.413, 0.816, 0.678),
    ("outdoors0", "EKF", "FFT"): (13.426, 3.210, 13.037, 0.892, 4.314),
    ("aspen11", "Graph", "Ours"): (7.791, 0.161, 7.789, 0.482, 2.488),
    ("aspen11", "Graph", "FFT"): (5.482, 0.883, 5.410, 0.493, 1.704),
    ("aspen11", "EKF", "Ours"): (6.821, 0.301, 6.815, 0.318, 2.264),
    ("aspen11", "EKF", "FFT"): (10.768, 0.992, 10.722, 0.580, 3.314),
    ("army2", "Graph", "Ours"): (2.959, 2.368, 1.775, 0.400, 1.281),
    ("army2", "Graph", "FFT"): (18.889, 1.041, 18.861, 0.825, 6.114),
    ("army2", "EKF", "Ours"): (5.724, 1.483, 5.528, 1.384, 2.051),
    ("army2", "EKF", "FFT"): (23.159, 0.796, 23.145, 0.602, 7.359),
    ("hallways0", "Graph", "Ours"): (1.980, 0.650, 1.870, 0.402, 1.450),
    ("hallways0", "Graph", "FFT"): (15.488, 2.103, 15.344, 0.398, 4.667),
    ("hallways0", "EKF", "Ours"): (1.360, 0.883, 1.035, 1.561, 1.337),
    ("hallways0", "EKF", "FFT"): (15.879, 1.423, 15.815, 1.925, 5.007),
}
EKF_CONFIG = "/opt/DBE-Radar/config/ekf_rio_coloradar.yaml"
LENGTH = {"outdoors0": 115.4, "aspen11": 78.9, "army2": 129.2,
          "hallways0": 111.4}


class Recorder:
    """Collects the poses of the running odometry."""

    def __init__(self):
        self.lock = threading.Lock()
        self.poses, self.scans, self.solves = [], set(), 0
        rospy.Subscriber("/ekf_rio/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/rio/odometry_navigation", Odometry, self.on_odom,
                         tcp_nodelay=True)
        rospy.Subscriber("/rio/odometry_optimizer", Odometry, self.on_solve,
                         tcp_nodelay=True)
        rospy.Subscriber("/rio/doppler_residual", DopplerResidual,
                         self.on_scan, tcp_nodelay=True)

    def reset(self):
        with self.lock:
            self.poses, self.scans, self.solves = [], set(), 0

    def counts(self):
        with self.lock:
            return len(self.poses), len(self.scans), self.solves

    def on_solve(self, _):
        with self.lock:
            self.solves += 1

    def add(self, stamp, pose):
        p, q = pose.position, pose.orientation
        with self.lock:
            self.poses.append([stamp.to_sec(), p.x, p.y, p.z,
                               q.x, q.y, q.z, q.w])

    def on_pose(self, msg):
        self.add(msg.header.stamp, msg.pose)

    def on_odom(self, msg):
        self.add(msg.header.stamp, msg.pose.pose)

    def on_scan(self, msg):
        with self.lock:
            self.scans.add(msg.header.stamp.to_nsec())


def read_bag(path):
    truth, imu, radar = [], [], []
    start = None
    with rosbag.Bag(path) as bag:
        for topic, msg, _ in bag.read_messages():
            stamp = msg.header.stamp.to_sec()
            if topic == "/ground_truth/pose":
                p, q = msg.pose.position, msg.pose.orientation
                truth.append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
            elif topic in ("/imu", "/imu/data_raw"):
                imu.append(stamp)
            elif topic == "/imu/data" and start is None:
                start = stamp
            elif topic in ("/radar/pcl", "/radar/cfar_detections"):
                radar.append(stamp)
    return np.array(truth), np.array(imu), np.array(radar), start


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(20)
        except subprocess.TimeoutExpired:
            process.kill()


def ekf_parameters(folder, zero_velocity):
    """Parameter file for the "calibration" argument of the EKF launch file.

    That argument points to calib_coloradar.yaml, which is not published; the
    extrinsics are in ekf_rio_coloradar.yaml (answer to upstream issue 1), so
    the same file is given again. The README says that zero-velocity tracking
    is not part of the evaluation, but the published file leaves the detector
    on. Unless zero_velocity is set, its threshold is put to 0, which no
    Doppler value can be below.
    """
    with open(EKF_CONFIG) as handle:
        text = handle.read()
    if not zero_velocity:
        text, count = re.subn(r"(?m)^thresh_zero_velocity:.*$",
                              "thresh_zero_velocity: 0.0", text)
        if count != 1:
            sys.exit("thresh_zero_velocity not found in " + EKF_CONFIG)
    path = os.path.join(folder, "ekf_rio_parameters")
    with open(path + ".yaml", "w") as handle:
        handle.write(text)
    return path


def run_ekf(folder, sequence, log, zero_velocity):
    with tempfile.TemporaryDirectory() as tmp:
        launch_ekf(folder, sequence, log, ekf_parameters(tmp, zero_velocity))


def launch_ekf(folder, sequence, log, parameters):
    cmd = ["roslaunch", "ekf_rio", "EKF_coloradar.launch",
           "enable_rviz:=false", "dataset_dir:=" + folder,
           "rosbag:=" + sequence,
           "calibration:=" + parameters]
    launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    try:
        launch.wait(600)
    finally:
        stop(launch)


def hide_zeros(msg):
    """Replace Doppler values that are exactly 0 by 1e-9 m/s.

    ethz-asl/rio tracks detections with velocity == 0.0f as static landmarks
    (zero-velocity tracking), which the README excludes from the evaluation.
    It would act on the FFT clouds only: the zero bin of the DBE clouds is
    3.55e-15 m/s. "radar/track_age: 0" in graph_rio_coloradar.yaml has the same
    effect (final drift equal within 13 mm on the four sequences).
    """
    offset = [f.offset for f in msg.fields if f.name == "doppler"][0]
    data = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step).copy()
    doppler = data[:, offset:offset + 4].copy().view(np.float32)
    doppler[doppler == 0.0] = 1e-9
    data[:, offset:offset + 4] = doppler.view(np.uint8)
    msg.data = data.tobytes()


def feed_graph(path, recorder, delay, zero_velocity):
    """Send a bag to ethz-asl/rio in lockstep; return the unanswered messages.

    Every IMU message and scan is acknowledged by an output of the node before
    the next one is sent, and IMU messages are held back for up to 0.3 s per
    scan while the optimiser thread is busy. The result then does not depend
    on the load of the computer, which it does with "rosbag play".

    Scans are sent `delay` seconds after their (unchanged) header stamp: the
    node drops a scan that arrives before the first IMU message newer than it
    (Rio::splitPropagation). In the authors' bags record time equals header
    stamp, so with a plain "rosbag play" it drops nearly every scan.
    """
    types = {"/imu/data": Imu, "/imu/data_raw": Imu,
             "/radar/cfar_detections": PointCloud2}
    pubs = {topic: rospy.Publisher(topic, kind, queue_size=100,
                                   tcp_nodelay=True)
            for topic, kind in types.items()}
    messages = []
    with rosbag.Bag(path) as bag:
        for topic, msg, stamp in bag.read_messages(list(types)):
            late = delay if topic == "/radar/cfar_detections" else 0.0
            if topic == "/radar/cfar_detections" and not zero_velocity:
                hide_zeros(msg)
            messages.append((stamp.to_sec() + late, topic, msg))
    messages.sort(key=lambda item: item[0])
    wait_until(lambda: all(p.get_num_connections() for p in pubs.values()), 30)
    time.sleep(2)  # static transform
    started = initial = False
    sent_scans = lost = 0
    for _, topic, msg in messages:
        poses, scans, solves = recorder.counts()
        pubs[topic].publish(msg)
        if topic == "/imu/data" and not initial:
            initial = True
            time.sleep(0.2)
        elif topic == "/imu/data_raw" and initial:
            if not started:
                # the first raw IMU message only creates the initial state
                started = True
                time.sleep(0.05)
                continue
            lost += not wait_until(lambda: recorder.counts()[0] > poses, 2)
            if recorder.counts()[2] < sent_scans:
                time.sleep(0.03)
        elif topic == "/radar/cfar_detections" and started:
            if wait_until(lambda: recorder.counts()[1] > scans, 2):
                sent_scans = solves + 1
            else:
                lost += 1
    for pub in pubs.values():
        pub.unregister()
    return lost


def wait_until(condition, seconds):
    end = time.time() + seconds
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.0005)
    return False


def run_graph(bag, log, recorder, delay, zero_velocity):
    launch = subprocess.Popen(
        ["roslaunch", "rio", "GRAPH_coloradar.launch", "visualize:=false",
         "nodelet_manager_on:=true"],
        stdout=log, stderr=subprocess.STDOUT)
    try:
        return feed_graph(bag, recorder, delay, zero_velocity)
    finally:
        stop(launch)


def interpolate(poses, stamps):
    """Positions linear, orientation from the nearest pose."""
    pos = np.stack([np.interp(stamps, poses[:, 0], poses[:, k])
                    for k in (1, 2, 3)], axis=1)
    right = np.clip(np.searchsorted(poses[:, 0], stamps), 1, len(poses) - 1)
    left = right - 1
    near = np.where(stamps - poses[left, 0] < poses[right, 0] - stamps,
                    left, right)
    return pos, poses[near, 4:8]


def evaluate(poses, truth):
    poses = poses[np.argsort(poses[:, 0], kind="stable")]
    keep = (truth[:, 0] >= poses[0, 0]) & (truth[:, 0] <= poses[-1, 0])
    truth = truth[keep]
    p_es, q_es = interpolate(poses, truth[:, 0])
    p_gt, q_gt = truth[:, 1:4], truth[:, 4:8]
    out = {}
    for name, count in (("first", 1), ("all", -1)):
        rot, trans = align_utils.alignPositionYaw(p_es, p_gt, q_es, q_gt, count)
        pos = p_es.dot(rot.T) + trans
        turn = np.eye(4)
        turn[:3, :3] = rot
        quat = np.array([tfs.quaternion_from_matrix(
            turn.dot(tfs.matrix_from_quaternion(q))) for q in q_es])
        e_trans, e_vec, _, e_ypr, _ = rpg_errors.compute_absolute_error(
            pos, quat, p_gt, q_gt)
        out["ape_" + name] = float(np.sqrt(np.mean(e_trans ** 2)))
        out["ape_yaw_deg_" + name] = float(
            np.degrees(np.sqrt(np.mean(e_ypr[:, 0] ** 2))))
        if name == "first":
            out["xyz"] = float(e_trans[-1])
            out["xy"] = float(np.linalg.norm(e_vec[-1, :2]))
            out["z"] = float(abs(e_vec[-1, 2]))
            out["yaw"] = float(abs(np.degrees(e_ypr[-1, 0])))
    out["length"] = float(
        np.linalg.norm(np.diff(p_gt, axis=0), axis=1).sum())
    out["gt_seconds"] = float(truth[-1, 0] - truth[0, 0])
    return out


def run_case(args, recorder, key, run):
    name, odometry, cloud = key
    sequence = SEQUENCES[name]
    kind = "Filter-RIO" if odometry == "EKF" else "Graph-RIO"
    folder = os.path.join(args.bags, kind, CLOUDS[cloud])
    truth, imu, radar, start = read_bag(os.path.join(folder, sequence + ".bag"))
    base = os.path.join(args.out, "%s_%s_%s_run%d" % (name, odometry, cloud, run))
    recorder.reset()
    begin = time.time()
    with open(base + ".log", "w") as log:
        if odometry == "EKF":
            run_ekf(folder, sequence, log, args.zero_velocity)
        else:
            unanswered = run_graph(os.path.join(folder, sequence + ".bag"),
                                   log, recorder, args.radar_delay,
                                   args.zero_velocity)
    time.sleep(1)
    with recorder.lock:
        poses = np.array(recorder.poses)
        scans, solves = len(recorder.scans), recorder.solves
    if len(poses) < 10:
        sys.exit("no poses from %s, see %s.log" % (odometry, base))
    np.savetxt(base + ".txt", poses, fmt="%.9f",
               header="stamp x y z qx qy qz qw (odometry frame)")
    with open(base + ".log") as log:
        text = log.read()
    result = evaluate(poses, truth)
    if odometry == "EKF":
        # read straight from the bag inside the node, nothing can be dropped
        # between processes; the node reports rejected or queued scans
        lost = len(re.findall(r"should not happen|Rejecting|too old", text))
        result["imu_share"] = float((poses[-1, 0] - poses[0, 0] + 0.1)
                                    / (imu[-1] - imu[0] - 1.0))
        result["scan_share"] = 1.0 - lost / float(len(radar))
    else:
        result["imu_share"] = len(poses) / float((imu > start).sum())
        result["scan_share"] = scans / float((radar > start).sum())
        result["solve_share"] = solves / float(scans)
        result["unanswered"] = unanswered
    result["poses"] = len(poses)
    result["seconds"] = time.time() - begin
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--zero-velocity", action="store_true",
                        help="keep the zero-velocity handling of both "
                             "odometries, as in the published files")
    parser.add_argument("--radar-delay", type=float, default=0.02,
                        help="delivery delay of the scans to the graph RIO [s]")
    parser.add_argument("--odometry", nargs="+", default=["EKF", "Graph"])
    parser.add_argument("--sequences", nargs="+", default=list(SEQUENCES),
                        choices=list(SEQUENCES))
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)

    core = subprocess.Popen(["roscore"], stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
    results = {}
    try:
        for _ in range(60):
            if rosgraph.is_master_online():
                break
            time.sleep(0.5)
        rospy.init_node("table3", anonymous=True, disable_signals=True)
        recorder = Recorder()
        for key in PAPER:
            if key[1] not in args.odometry or key[0] not in args.sequences:
                continue
            for run in range(1, args.runs + 1):
                res = run_case(args, recorder, key, run)
                results.setdefault(key, []).append(res)
                print("[run] %-9s %-5s %-4s run %d: drift XYZ %.3f XY %.3f Z "
                      "%.3f m, yaw %.2f deg, APE %.3f m (first pose) %.3f m "
                      "(all poses); APE yaw %.2f deg; IMU %.1f %%, scans %.1f %%, "
                      "solves %.1f %%, %.0f s"
                      % (key + (run, res["xyz"], res["xy"], res["z"],
                                res["yaw"], res["ape_first"], res["ape_all"],
                                res["ape_yaw_deg_all"],
                                100 * res["imu_share"],
                                100 * res["scan_share"],
                                100 * res.get("solve_share", 1.0),
                                res["seconds"])),
                      flush=True)
    finally:
        stop(core)
    with open(os.path.join(args.out, "results.json"), "w") as handle:
        json.dump({" ".join(k): v for k, v in results.items()}, handle, indent=1)
    sys.exit(report(results))


def report(results):
    print("\nFinal drift, mean of the runs (paper: Table III)")
    print("%-9s %-5s %-4s | %7s %6s | %7s %6s | %5s | %6s %6s"
          % ("sequence", "RIO", "pcl", "XYZ [m]", "[%]", "paper", "[%]",
             "close", "APE", "paper"))
    mean, close, complete = {}, 0, True
    for key, runs in results.items():
        mean[key] = np.mean([r["xyz"] for r in runs])
        length = LENGTH[key[0]]
        ours, paper = 100 * mean[key] / length, 100 * PAPER[key][0] / length
        near = abs(ours - paper) <= 1.5
        close += near
        complete &= all(r["imu_share"] >= 0.99 and r["scan_share"] >= 0.99
                        and r.get("solve_share", 1.0) >= 0.99 for r in runs)
        print("%-9s %-5s %-4s | %7.3f %6.1f | %7.3f %6.1f | %5s | %6.3f %6.3f"
              % (key + (mean[key], ours, PAPER[key][0], paper,
                        "yes" if near else "no",
                        np.mean([r["ape_all"] for r in runs]), PAPER[key][4])))
    winners = pairs = lower = 0
    for name, odometry, cloud in mean:
        if cloud == "Ours":
            ours, fft = (name, odometry, "Ours"), (name, odometry, "FFT")
            pairs += 1
            lower += mean[ours] < mean[fft]
            winners += ((mean[ours] < mean[fft]) ==
                        (PAPER[ours][0] < PAPER[fft][0]))
    print("DBE cloud better than FFT cloud in %d of %d pairs; same winner as "
          "the paper in %d of %d (criterion >= 7 of 8)"
          % (lower, pairs, winners, pairs))
    print("within 1.5 points of the paper's drift: %d of %d cells "
          "(criterion >= 12 of 16)" % (close, len(mean)))
    print("all IMU messages and scans processed (>= 99 %%): %s" % complete)
    passed = (winners >= 7 / 8.0 * pairs and close >= 0.75 * len(mean)
              and complete)
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    main()
