#!/usr/bin/env python3
"""Fly the authors' planner in their AirSim scene and judge every flight from the simulator's own data.

A flight is a success only if the simulator's ground truth passes the goal and the simulator
has reported no contact since take-off. Messages of the planner are not used.
"""
import argparse
import csv
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time

import msgpackrpc

VEHICLE = "drone_1"
# Desired speed: (success rate in % read from Fig. 6, median actual speed in m/s read from Fig. 7), scenario 1.
PAPER = {2: (100, 1.85), 4: (100, 3.9), 6: (100, 5.7), 8: (100, 7.95), 10: (65, 9.9)}
KEYS = ["flight", "speed", "result", "end_x", "end_y", "end_z", "object", "start_x", "start_y",
        "median_vx", "max_vx"]


class Sim:
    """Small client of the AirSim RPC interface."""

    def __init__(self, timeout=20):
        self.client = msgpackrpc.Client(
            msgpackrpc.Address("127.0.0.1", 41451),
            timeout=timeout, pack_encoding="utf-8", unpack_encoding="utf-8")

    def call(self, name, *args):
        return self.client.call(name, *args)

    def state(self):
        kin = self.call("simGetGroundTruthKinematics", VEHICLE)
        pos, vel = kin["position"], kin["linear_velocity"]
        return ((pos["x_val"], -pos["y_val"], -pos["z_val"]),
                (vel["x_val"], -vel["y_val"], -vel["z_val"]))

    def contact(self):
        return self.call("simGetCollisionInfo", VEHICLE)


def changed_launch(out, clock, delay):
    """Copy of the authors' launch file with a slower clock or with a later start of the simulator bridge."""
    pkg = subprocess.run(["rospack", "find", "avoid_mpc"], check=True, stdout=subprocess.PIPE)
    with open(os.path.join(pkg.stdout.decode().strip(), "launch/mpc_obstacle_avoidance_sim.launch")) as f:
        text = f.read()
    node = '<node name="airsim_node" pkg="airsim_ros_pkgs" type="airsim_node" output="$(arg output)">'
    image = 'name="update_airsim_img_response_every_n_sec" type="double" value="0.033"'
    if text.count(node) != 1 or text.count(image) != 1:
        sys.exit("[demo] unexpected launch file")
    new = node
    if delay > 0:
        # airsim_node lets the drone fall from z = 0 when it starts, and bfctrl takes the first height that it
        # receives as its zero. A later start of airsim_node changes this height, but does not fix it.
        new = new.replace(">", ' launch-prefix="/opt/demo/delayed.sh %g">' % delay)
    if clock != 1:
        # Only airsim_node stays on the wall clock: it reads the simulator and publishes /clock.
        new = ('<param name="/use_sim_time" value="true"/>\n' + new
               + '\n<remap from="/use_sim_time" to="/airsim_node_uses_wall_time"/>'
               + '\n<remap from="~clock" to="/clock"/>')
        text = text.replace(image, image.replace("0.033", "%.4f" % (0.033 / clock)))
        text = text.replace('<arg name="publish_clock" default="false"/>', '<arg name="publish_clock" default="true"/>')
    copy = os.path.join(out, "authors_changed.launch")
    with open(copy, "w") as f:
        f.write(text.replace(node, new))
    with open("/opt/demo/flight.launch") as f:
        text = f.read()
    path = os.path.join(out, "flight_changed.launch")
    with open(path, "w") as f:
        f.write(text.replace("$(find avoid_mpc)/launch/mpc_obstacle_avoidance_sim.launch", copy))
    return path


def start_sim(sim_dir, out, clock):
    """Start the simulator off screen with its RPC server on the local address."""
    with open(os.path.join(sim_dir, "settings.json")) as f:
        settings = json.load(f)
    settings["LocalHostIp"] = "127.0.0.1"
    settings["ClockSpeed"] = clock
    path = os.path.join(out, "settings.json")
    with open(path, "w") as f:
        json.dump(settings, f, indent=1)
    log = open(os.path.join(out, "simulator.log"), "w")
    exe = os.path.join(sim_dir, "tune_test/Binaries/Linux/tune_test-Linux-Shipping")
    proc = subprocess.Popen([exe, "tune_test", "-RenderOffscreen", "-nosound", "-settings=" + path],
                            cwd=sim_dir, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    end = time.time() + 90
    while time.time() < end:
        if proc.poll() is not None:
            sys.exit("[demo] the simulator ended with code %s" % proc.returncode)
        try:
            if Sim(timeout=3).call("ping"):
                time.sleep(3)
                return proc
        except (msgpackrpc.error.TransportError, msgpackrpc.error.TimeoutError):
            time.sleep(1)
    sys.exit("[demo] the simulator did not answer in 90 s")


def stop(proc, timeout=20):
    """Stop a process group: first politely, then by force."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is None:
            os.killpg(proc.pid, sig)
        try:
            proc.wait(timeout)
            return
        except subprocess.TimeoutExpired:
            continue


def fly(sim, speed, goal, out, name, overrides, launch, clock, delay):
    """One flight: returns the result and writes the track of the drone."""
    folder = os.path.join(out, name)
    os.makedirs(folder, exist_ok=True)
    log = open(os.path.join(folder, "roslaunch.log"), "w")
    cmd = ["roslaunch", launch, "speed:=%s" % speed,
           "bag_dir:=%s/" % folder]
    if overrides:
        cmd.append("overrides:=" + overrides)
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    begin = time.time()
    limit = (40 + 2.5 * goal / speed) / clock
    track, contacts = [], []
    start = stamp = airborne = None
    result = "timeout"
    while time.time() - begin < limit:
        now = time.time() - begin
        pos, vel = sim.state()
        con = sim.contact()
        track.append((now,) + pos + vel)
        if proc.poll() is not None:
            result = "launch ended"
            break
        if airborne is None:
            if now > 25 / clock + delay:
                result = "no take-off"
                break
            # The authors' node resets the simulator and draws a random start: wait for the climb.
            if now > 3 + delay and vel[2] > 0.3 and max(abs(pos[0]), abs(pos[1])) < 1 and len(track) > 10:
                ground = track[-10][3]
                if start is None:
                    start = (pos[0], pos[1], ground)
                if pos[2] - start[2] > 0.5:
                    airborne = now
                    stamp = con["time_stamp"]
            time.sleep(0.02)
            continue
        if con["time_stamp"] != stamp:
            stamp = con["time_stamp"]
            contacts.append((now, con["object_name"]) + pos)
            result = "collision"
            break
        if pos[0] >= goal:
            result = "goal"
            break
        time.sleep(0.02)
    stop(proc)
    log.close()
    with open(os.path.join(folder, "track.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "x", "y", "z", "vx", "vy", "vz"])
        writer.writerows([["%.4f" % v for v in row] for row in track])
    end = track[-1]
    row = {"flight": name, "speed": speed, "result": result,
           "end_x": round(end[1], 2), "end_y": round(end[2], 2), "end_z": round(end[3], 2),
           "object": contacts[0][1] if contacts else "",
           "start_x": round(start[0], 3) if start else "", "start_y": round(start[1], 3) if start else ""}
    if start:
        # Forward speed between 10 m after the start and the end of the flight.
        vx = sorted(r[4] for r in track if airborne and r[0] >= airborne and r[1] - start[0] > 10)
        if vx:
            row["median_vx"] = round(vx[len(vx) // 2], 2)
            row["max_vx"] = round(vx[-1], 2)
    return row


def append_csv(path, row):
    """Add one flight to the table, so that an interrupted series can be continued."""
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        writer = csv.DictWriter(f, KEYS)
        if new:
            writer.writeheader()
        writer.writerow(row)


def judge(speed, rows):
    """Compare one speed with the paper: success rate of Fig. 6 (scenario 1) and median speed of Fig. 7.

    Returns (working part, success rate): the first is met if a flight reached the goal and the speed agrees.
    A start without take-off counts as a failed flight.
    """
    n = len(rows)
    good = sum(r["result"] == "goal" for r in rows)
    speeds = [r["median_vx"] for r in rows if r["result"] == "goal"]
    if speed not in PAPER or not speeds:
        print("[demo] %g m/s: %d of %d flights without contact" % (speed, good, n))
        return bool(speeds), bool(speeds)
    rate, ref = PAPER[speed]
    # Smallest number of successes that is still likely (95 %) with the rate of the paper (100 % taken as 90 %).
    p = min(rate, 90) / 100.0
    need = max(k for k in range(n + 1)
               if sum(math.comb(n, m) * p ** m * (1 - p) ** (n - m) for m in range(k, n + 1)) >= 0.95)
    median = statistics.median(speeds)
    speed_ok, rate_ok = abs(median / ref - 1) < 0.15, good >= need
    print("[demo] %g m/s, success: %d of %d flights without contact (paper %d %%, needed here %d): %s"
          % (speed, good, n, rate, need, "PASS" if rate_ok else "FAIL"))
    print("[demo] %g m/s, median forward speed: %.2f m/s (paper %.2f, limit 15 %%): %s"
          % (speed, median, ref, "PASS" if speed_ok else "FAIL"))
    return speed_ok, rate_ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default=os.environ.get("SIM_DIR", "/sim/Obstacles"))
    ap.add_argument("--out", default=os.environ.get("OUT_DIR", "/out"))
    ap.add_argument("--speeds", type=float, nargs="+", default=[4.0, 8.0])
    ap.add_argument("--flights", type=int, default=3)
    ap.add_argument("--first", type=int, default=0, help="number of the first flight")
    ap.add_argument("--goal", type=float, default=34.0, help="x of the goal in m (last obstacle: 31.6)")
    ap.add_argument("--tag", default="")
    ap.add_argument("--overrides", default="", help="YAML file with other planner parameters")
    ap.add_argument("--clock", type=float, default=1.0, help="speed of the simulator's clock (1: real time)")
    ap.add_argument("--bridge-delay", type=float, default=0.0, help="start airsim_node this many seconds later")
    ap.add_argument("--stop-file", default="", help="start no new flight while this file exists")
    ap.add_argument("--scene", action="store_true", help="only write the list of scene objects")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    launch = "/opt/demo/flight.launch"
    if args.clock != 1 or args.bridge_delay > 0:
        launch = changed_launch(args.out, args.clock, args.bridge_delay)
    simproc = start_sim(args.sim, args.out, args.clock)
    rows = []
    path = os.path.join(args.out, "flights%s.csv" % ("_" + args.tag if args.tag else ""))
    done = set()
    if os.path.exists(path):
        with open(path, newline="") as f:
            done = {r["flight"] for r in csv.DictReader(f)}
    try:
        sim = Sim()
        if args.scene:
            names = sim.call("simListSceneObjects", ".*")
            scene = {}
            for name in names:
                pose = sim.call("simGetObjectPose", name)["position"]
                scale = sim.call("simGetObjectScale", name)
                scene[name] = [pose["x_val"], -pose["y_val"], -pose["z_val"],
                               scale["x_val"], scale["y_val"], scale["z_val"]]
            with open(os.path.join(args.out, "scene.json"), "w") as f:
                json.dump(scene, f, indent=1)
            print("[demo] %d objects" % len(scene))
            return
        for speed in args.speeds:
            for i in range(args.first, args.first + args.flights):
                name = "%sv%g_%02d" % (args.tag, speed, i)
                if name in done or (args.stop_file and os.path.exists(args.stop_file)):
                    continue
                row = fly(sim, speed, args.goal, args.out, name, args.overrides, launch, args.clock, args.bridge_delay)
                rows.append(row)
                append_csv(path, row)
                print("[flight] " + json.dumps(row), flush=True)
    finally:
        stop(simproc, 10)
    works, rates = bool(rows), bool(rows)
    for speed in args.speeds:
        speed_ok, rate_ok = judge(speed, [r for r in rows if r["speed"] == speed])
        works, rates = works and speed_ok, rates and rate_ok
    print("[demo] working parts (the planner reaches the goal at every speed, and the speed agrees): "
          + ("PASS" if works else "FAIL"))
    print("[demo] success rates (limits above): " + ("PASS" if rates else "FAIL"))
    print("[demo] The exit code covers the working parts only; STRICT=1 includes the success rates. "
          "With few flights the success rate varies by chance.")
    strict = os.environ.get("STRICT", "0") == "1"
    sys.exit(0 if works and (rates or not strict) else 1)


if __name__ == "__main__":
    main()
