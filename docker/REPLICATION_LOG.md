---
venue: IROS
year: 2025
repo: SJTU-ViSYS-team__avoid-mpc
url: https://github.com/SJTU-ViSYS-team/avoid-mpc
commit: "0471778"
paper: Mapless Collision-Free Flight via MPC using Dual KD-Trees in Cluttered Environments
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/get_simulator.sh, docker/demo/ (run_demo.sh, fly.py, flight.launch, delayed.sh, no_overrides.yaml), docker/suggested_fixes.patch
base_image: ros:noetic-perception-focal
gpu_required: "yes (Vulkan rendering of the depth camera; the simulator also starts on the CPU with Mesa lavapipe, but no complete flight was made that way)"
data: "downloaded: the authors' AirSim scene Obstacles.zip, 0.19 GB (Zenodo 15004895, CC BY 4.0)"
demo: "flies the released planner through the authors' AirSim obstacle field (scenario 1 of Fig. 6) at given speeds and judges each flight from the simulator's ground truth and contact reports"
run_command: "docker build -t avoid-mpc-demo . && bash docker/get_simulator.sh <sim> && docker run --rm --init --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -v <sim>:/sim:ro -v <out>:/out avoid-mpc-demo"
result: partial
result_detail: "Released planner flown in the authors' AirSim scene (Fig. 6, scenario 1), 20 flights per speed: success 75/90/90/90/35 % at 2/4/6/8/10 m/s (paper 100/100/100/100/65 %), median speeds within 6 % of Fig. 7; the criterion written before is missed at 2 and 10 m/s. Two more starts (4 and 8 m/s), where the drone stayed on the floor, were repeated; counted as failures they give 85 % there too. Extra runs with the simulator at half speed reach 26 of 30 at 10 m/s, which points to delays on our shared computer. Other scenarios and baselines are not released"
fixes: "CasADi 3.6.4 built from source and its thirdparty/lib put in the loader path (planner died with exit -6, IPOPT plugin not found); quadrotor_msgs built before avoid_mpc (undeclared dependency); LocalHostIp of the simulator set to 127.0.0.1; no tracked file changed"
image_size: 4.9 GB
build_minutes: 17
work_minutes: 185
date: "2026-12-25"
---

## Summary

The released planner runs in the authors' own AirSim scene, which is the scene of "Scenario 1" in Fig. 6 of the
paper (20 pillars, 2 horizontal beams and 9 spheres between x = 4 and 31 m). With the released parameters and only the
desired speed changed, 20 valid flights were made at each of 2, 4, 6, 8 and 10 m/s.

| Desired speed | Success, paper (Fig. 6, scenario 1) | Success, here | Median forward speed, paper (Fig. 7, read from the plot) | Median forward speed, here |
| --- | --- | --- | --- | --- |
| 2 m/s | 100 % | 15/20 = 75 % | 1.85 m/s | 1.74 m/s |
| 4 m/s | 100 % | 18/20 = 90 % | 3.9 m/s | 3.85 m/s |
| 6 m/s | 100 % | 18/20 = 90 % | 5.7 m/s | 5.78 m/s |
| 8 m/s | 100 % | 18/20 = 90 % | 7.95 m/s | 7.84 m/s |
| 10 m/s | 65 % | 7/20 = 35 % | 9.9 m/s | 9.73 m/s |

The criterion, written before the first flight, asked for at least 18 of 20 at 2 to 8 m/s, at least 9 of 20 at 10 m/s
and median speeds within 15 %. The speeds agree within 6 %, and the success rates at 4, 6 and 8 m/s meet it; 2 and
10 m/s do not. **Result of the criterion: FAIL**, so the replication is `partial`.

Two more starts (4 and 8 m/s) never took off and were repeated, as the criterion says; counted as failures they give
18/21 at 4 and at 8 m/s, or 17 of the first 20, which would miss the limit there as well (see the reviewer note).

Extra flights made after the criterion had failed point to delays on this computer as an important reason at 10 m/s: with the simulator at half
speed, so that every program has twice the time, 26 of 30 flights at 10 m/s succeed. This is an indication, not a new result: those flights
do not count, and 2 m/s was not tested this way.

Not covered: the other three AirSim scenarios and the Flightmare comparison (Fig. 5, Table I) are not released, and neither are the
settings of Ego-Planner and the other planners.

## Repository

- `roswrapper/ros/src/avoid_mpc`: the planner (depth image to two KD-trees, MPC with CasADi and IPOPT, compiled from
  C code that `tools/mpc_obstacle_casadi.py` generates).
- `roswrapper/ros/src/betaflight_ctrl`: low-level controller, state machine and messages. `roswrapper/ros/src/airsim_ros_pkgs`:
  bridge to AirSim. `AirLib`, `MavLinkCom`, `rpclib`: copies from AirSim.
- MIT licence (betaflight_ctrl: GPLv3). The simulator is a separate download.
- State of the repository: the local clone is the present head of `main` (0471778, 2 December 2025). The push of 23 December 2026
  went to another branch, `feat/casadi-system-identification`, which has no common history with `main`
  and holds later work (learned depth costs, acados). It was not used.

## Steps

1. **Criterion.** `CRITERION.txt` was written after listing the objects of the scene (`simListSceneObjects`) and before the first
   flight of the planner. A flight is a success if the ground truth passes x = 34 m (the last obstacle ends at 31.6 m) and the simulator
   reports no contact after take-off.
2. **CasADi.** The pip wheel 3.6.4 has IPOPT and MUMPS and is used for the generator, but its C++ library cannot be linked with ROS: it is
   compiled with `_GLIBCXX_USE_CXX11_ABI=0`. CasADi 3.6.4 is therefore built from source with the options of the README (5 minutes with 2 jobs).
3. **Workspace.** `avoid_mpc` uses `quadrotor_msgs` but its `package.xml` does not declare it. In a clean workspace
   `catkin build avoid_mpc` stops with `Could not find a package configuration file provided by "quadrotor_msgs"` (issue 2).
   Building `quadrotor_msgs` first solves it.
4. **Simulator.** With the `settings.json` of the download the program aborts at the start (`terminating with uncaught
   exception of type std::__1::system_error`, signal 6): it has `"LocalHostIp": "192.168.0.100"`, an address that this computer
   does not have. With `127.0.0.1`, which is also the address that the launch file uses, it runs with `-RenderOffscreen` on the RTX 3090 as a normal user.
5. **Planner dies with exit code -6** (the symptom of issue 3). Here the cause was
   `Plugin 'ipopt' is not found`, because `libcasadi_nlpsol_ipopt.so` does not find `libcoinmumps.so.3` in `thirdparty/lib`.
   `ldconfig` with that folder solves it. Whether issue 3 had the same cause is not known.
6. **First flights** to test the harness, not counted: 1 of 2 at 4 m/s with `--cpus=3` only, then 1 of 1 at 4 and at 8 m/s with three fixed cores
   as well (`--cpuset-cpus`). With only a quota the odometry had gaps of up to 0.4 s; with fixed cores the longest gap of the counted series was 51 ms.
7. **Counted series**: 102 flights in batches of 5, the GPU checked before each batch. The bridge of the authors resets the simulator
   before every flight and draws a start within 0.5 m. After 10 flights the harness was changed to end a start without take-off after 25 s; a fault
   in the batch script skipped some flights, which were made at the end.
8. **Check of the judge.** The authors' `bag_record.py` keeps its own collision flag. It is false in all 76 successes and
   true in 23 of the 24 collisions found here.
9. **After the criterion had failed** (none of this counts for the result): flights at 10 m/s with a later start of the bridge, other flight heights and
   the simulator at half speed, partly with a planner that also writes its solver times (table below).
10. **Final image**, default command (3 flights at 4 and 3 at 8 m/s), run once: 3 of 3 and 1 of 3, so it printed `[demo] RESULT: FAIL`. These flights are not in the table.

## Result

```
2 m/s: 20 flights, 0 without take-off, success 15/20 = 75 % (paper 100 %); median vx 1.74 (Fig. 7 1.85, -5.7 %), p25 0.27 p75 1.96, n 17197; max|y| 1.7
     v2_03 collision Cube14_13 x=17.6 mean z=1.21
     v2_10 collision Cube8 x=17.4 mean z=1.15
     v2_14 collision Cube14_13 x=17.6 mean z=1.21
     v2_17 collision Cube14_13 x=17.7 mean z=1.21
     v2_08 collision Cube14_13 x=18.0 mean z=1.27
     mean z of successes: 0.52 1.18 1.37 1.24 1.24 1.34 0.51 1.15 1.33 1.28 1.16 0.52 1.28 1.36 1.25
4 m/s: 21 flights, 1 without take-off, success 18/20 = 90 % (paper 100 %); median vx 3.85 (Fig. 7 3.9, -1.2 %), p25 3.67 p75 3.91, n 6299; max|y| 1.4
     v4_04 collision Cube14_13 x=17.7 mean z=1.17
     v4_07 no take-off  x=2.0 mean z=-1.67
     v4_14 collision Cube14_13 x=17.7 mean z=1.17
     mean z of successes: 0.51 1.23 1.41 1.27 0.51 1.35 1.35 1.32 1.36 1.36 1.34 1.24 1.25 1.35 1.21 0.52 1.29 0.52
6 m/s: 20 flights, 0 without take-off, success 18/20 = 90 % (paper 100 %); median vx 5.78 (Fig. 7 5.7, +1.4 %), p25 5.61 p75 5.90, n 4037; max|y| 2.0
     v6_04 collision Sphere9 x=23.0 mean z=0.48
     v6_06 collision Cube14_13 x=17.7 mean z=1.17
     mean z of successes: 1.24 0.49 1.22 0.48 1.20 0.50 1.32 1.21 1.21 0.51 1.20 1.21 1.34 1.31 1.22 1.14 1.17 1.30
8 m/s: 21 flights, 1 without take-off, success 18/20 = 90 % (paper 100 %); median vx 7.84 (Fig. 7 7.95, -1.4 %), p25 7.67 p75 7.92, n 2906; max|y| 1.7
     v8_01 no take-off  x=33.3 mean z=-1.01
     v8_09 collision Cube2 x=11.1 mean z=0.97
     v8_17 collision Cube22 x=7.2 mean z=0.35
     mean z of successes: 0.56 1.41 1.23 0.88 1.08 1.24 1.29 0.47 1.19 1.19 1.13 0.46 1.35 1.21 1.14 1.16 1.11 1.18
10 m/s: 20 flights, 0 without take-off, success 7/20 = 35 % (paper 65 %); median vx 9.73 (Fig. 7 9.9, -1.7 %), p25 9.51 p75 9.93, n 1390; max|y| 1.9
     v10_00 collision Cube2 x=11.1 mean z=1.26
     v10_01 collision Cube2 x=11.2 mean z=0.88
     v10_02 collision Cube2 x=11.0 mean z=0.98
     v10_03 collision Cube14_13 x=17.7 mean z=0.96
     v10_04 collision Cube14_13 x=17.7 mean z=1.11
     v10_06 collision Cube8 x=17.5 mean z=0.14
     v10_08 collision Cube14_13 x=17.9 mean z=0.72
     v10_09 collision Cube8 x=17.5 mean z=1.12
     v10_10 collision Cube5 x=26.1 mean z=1.25
     v10_12 collision Cube14_13 x=17.6 mean z=1.03
     v10_14 collision Cube14_13 x=18.0 mean z=1.10
     v10_16 collision Cube8 x=17.5 mean z=1.05
     v10_18 collision Cube14_13 x=17.7 mean z=0.90
     mean z of successes: 1.19 1.23 1.29 1.28 1.31 1.21 1.13
```

Of the 24 collisions, 13 are with the beam at x = 17.9 m, z = 1.0 m (`Cube14_13`), 4 with the pillar `Cube2` and 4 with the pillar `Cube8`.

Final image with its default command:

```
[demo] 4 m/s: 3 of 3 flights without contact (paper 100 %, needed here 2), median forward speed 3.85 m/s (paper 3.90): ok
[demo] 8 m/s: 1 of 3 flights without contact (paper 100 %, needed here 2), median forward speed 7.74 m/s (paper 7.95): not ok
[demo] RESULT: FAIL
```

### Extra flights at 10 m/s (after the criterion had failed, not counted)

| Simulator clock | Changed | Usual flight height | Success | Median time of a planning step |
| --- | --- | --- | --- | --- |
| real time | nothing (counted series) | 1.2 m | 7/20 | not measured |
| real time | bridge started 3 s later | 1.2 m | 2/9 (+1 without a valid take-off) | not measured |
| real time | `height` 1.65 | 1.4 m | 10/20 | not measured |
| real time | `height` 0.75 | mostly 0.5 m | 2/20 | 44 ms |
| half speed | bridge started 3 s later | 0.5 m | 9/10 | 30 ms |
| half speed | same, `height` 2.2 | 1.2 m | 17/20 | 31 ms |

- The planner is meant to run every 33 ms. In real time at low height 65 % of its steps took longer. At half speed the same 30 ms are only
  15 ms of flight, and all other delays (images, controller) are halved too. The test does not tell which delay matters.
- The half-speed rows differ from the counted series also in the start of the bridge, but this change alone did not help in real time (2/9).
- The test at 2 m/s with the later start gave 5 of 5; it was stopped there.
- **Height of the flight.** The bridge resets the drone to z = 0 at its start and the drone falls to the floor (z = -0.95). `bfctrl` takes the first height it
  receives as its zero, so the flight height depends on which program is ready first. In the counted series the flights with a zero above -0.18 m had 7 of 10 at
  10 m/s, the others 0 of 10. This split was chosen after seeing the data, and raising `height` gave only 10/20 (Fisher's test against 7/20: p = 0.52), so
  height alone does not explain the difference.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SJTU-ViSYS-team__avoid-mpc.git
cd SJTU-ViSYS-team__avoid-mpc
docker build -t avoid-mpc-demo .
bash docker/get_simulator.sh <sim>
mkdir -p <out> && chmod 777 <out>
# default: 3 flights at 4 and at 8 m/s
docker run --rm --init --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v <sim>:/sim:ro -v <out>:/out avoid-mpc-demo
# the counted series
docker run --rm --init --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v <sim>:/sim:ro -v <out>:/out avoid-mpc-demo \
  bash /opt/demo/run_demo.sh --speeds 2 4 6 8 10 --flights 20
```

`<out>/flights.csv` has one line per flight; each flight has a folder with its track, the ROS log and the authors' bag.

## Limitations / notes

- **Limits used here.** Builds with 2 jobs; every container with `--cpus=3 --memory=24g`, the simulator runs also with fixed cores. The GPU was checked before
  each run; in two early test runs, not counted, another job used the GPU for part of the time.
- **Without a GPU** one flight at a quarter of the speed was tried (Mesa lavapipe): the simulator ran, but the drone fell below the floor at the start and never flew.
- **Computer.** Everything (Unreal Engine, bridge, controller, planner) shared 3 cores of an i7-11700KF on a host with other work (load average
  3 to 25, median 9). The simulator alone took about 1.75 cores. The commands of the planner came every 33 ms in the median, but the slowest
  tenth of the intervals was typically above 47 to 62 ms. The paper gives 30 ms for one plan and does not name the computer of the simulations.
- The paper gives neither the goal distance nor the number of flights for Fig. 6; x = 34 m and 20 flights are choices made here.
- The released parameters differ from the text: `drone_radius` (the threshold r_q) is 0.5 m, not 1.0 m, and `safety_distance` is 0.2 m, not 0.15 m.
  The text says that r_q can be reduced in denser scenes. The released values were used.
- **Edge KD-tree** (`FrameKDMap.cpp`, `BuildEdgeCloud`): the edge points are placed with `mCurFrame.Twc * mParamTbc * pointCam`. `Twc` is
  already the camera pose (`AddVertex` sets it to `mat4Twb * mParamTbc`, and `PtIsInFrame` uses it that way), so the camera transform is applied twice, and with the
  pose of the previous image. The obstacle points use `mat4Twb * mParamTbc * pointCam`. In 50 flights with
  an instrumented copy, stored and correct places of the edge points were on average 7 to 8 m apart. The tree is rarely used: a way-point was moved to an edge point
  in about 2 to 7 % of the planning steps. The effect of correcting it was tested later (see "Checks for the pull request").
- `PlanWapionts` moves only the first of the 30 way-points (`ptIndex < 1`) to an edge point; the paper describes this for all colliding way-points.
- `-march=native` ties the binaries to the computer that builds the image.

## Reviewer note (2026-12-25)

- **All 193 flights were counted again** from the tracks of the simulator with an own script (102 of the series, 85 extra, 6 of the final image): every success passes x = 34 m and no collision flight does. The median speeds are the same (1.74, 3.85, 5.78, 7.84, 9.73 m/s). Each track begins with the end of the flight before, up to the reset; this part must be cut off.
- **The two repeated starts are doubtful exclusions.** The criterion allows a repetition when the simulator or ROS did not start. In `v4_07` and `v8_01` both ran and the drone was under control, but it never rose: it slid along the floor, in `v8_01` as far as x = 33 m (cause: see "Checks for the pull request"). If they count as failed flights, 4 and 8 m/s have 17 successes in the first 20 flights, and the criterion is met only at 6 m/s. The result (FAIL) is the same.
- The double camera transform was confirmed in the source: `AddVertex` stores `Twc = mat4Twb * mParamTbc`, and `BuildEdgeCloud` multiplies `mCurFrame.Twc * mParamTbc * pointCam`, before `Twc` is set for the new image. `PlanWapionts` has the loop `ptIndex < 1`.
- The criterion file is unchanged since before the first flight.
- That delays of the shared computer explain the lower rates is likely at 10 m/s only; the five collisions at 2 m/s had no explanation when this note was written (see the next section).

## Checks for the pull request (2026-12-25)

Made after the replication. None of these flights changes its result.

- **Starts on the floor explained.** In `v4_07` and `v8_01` the drone fell through the floor of the simulator just after the reset (to z = -8.4 and -7.5 m) and
  put back on it within 2 s. In between `bfctrl` had taken its zero below the floor (z = -4.1 and -2.9 m), so the wanted flight height was
  below the floor too, and the drone stayed on it.
- **Start height.** `airsim_node` waits 0.1 s after the reset. The drone falls 0.95 m to the floor, and `bfctrl` takes the first height that it receives as its zero, so
  the same `height` of 1.5 m gives flights at z = 0.5 to 1.4 m. The README gives no start order that avoids this. The documentation of the later ROS 2 branch
  (`docs/airsim.md`) describes a wait of 2 s after the start pose (`initial_pose_settle_sec`). With 2 s instead of 0.1 s in `airsim_ros_wrapper.cpp`,
  all 45 starts had the same zero (-0.950 to -0.953 m) and none stayed on the floor.
- **The five collisions at 2 m/s have a cause: the height of the flight.** The beam `Cube14_13` (x = 17.9 m) reaches from z = 0.85 to 1.15 m. A drone at almost this height stops in
  front of it, moves sideways for several seconds (up to 40 s), and then passes or touches the beam or the pillar `Cube8` beside it. All five collisions came from
  a height of 1.16 to 1.24 m before the beam.

  | 2 m/s, unmodified planner | Height before the beam 1.10 to 1.28 m | Lower or higher |
  | --- | --- | --- |
  | counted series | 8/13 | 7/7 |
  | new flights, usual start | 6/14 | 6/6 |
  | new flights, 2 s wait and `height` 2.15 (always z = 1.17 m) | 5/20 | - |

  The limits of 1.10 and 1.28 m were chosen after the counted series and written down before the new flights.
- **Edge KD-tree, position.** A test program gave `FrameKDMap` ray-cast depth images of one box at a known place. With the released code the edge points are 5.0 to 5.4 m (median) away from
  the box, and in the first image, where `Twc` is not set yet, all were at the origin. With `mat4Twb * mParamTbc * pointCam` they are 0.2 to 0.3 m away.
- **Edge KD-tree, flights.** 20 flights for each case, alternated in the same session, expectation written before:

  | | Released | Edge points corrected | Fisher's test |
  | --- | --- | --- | --- |
  | 10 m/s | 6/20 | 2/20 | p = 0.24 |
  | 2 m/s | 12/20 | 18/20 | p = 0.06 |
  | 2 m/s, all at z = 1.17 m | 5/20 | 7/20 | p = 0.73 |

  In the second row the corrected planner had, by chance, fewer flights at the height of the beam (9 against 14), so the third row was added, with the same height in
  all flights. **No effect of the correction on the success rate could be shown.** A first batch of 4 flights was discarded, because the corrected planner did not start (fault of the test script).
- The branch `feat/casadi-system-identification` contained the same line until commit 91b8229, which replaced the KD-trees by a learned cost. The line was never changed.
- **Demo.** It now prints each criterion with the same limits, counts a start without take-off as a failed flight, and its exit code covers only the working parts (a flight reaches the goal at
  every speed, and the speed agrees); `STRICT=1` includes the success rates. Built from a fresh clone of this branch and run once with the default command: 3 of 3 flights at 4 m/s (median 3.88 m/s) and 3 of 3 at 8 m/s (7.72 m/s),
  exit code 0. With 3 flights this differs from the first run (3 of 3 and 1 of 3) by chance.
- `docker/suggested_fixes.patch` has both changes (edge points, 2 s wait). It is not applied in the image.
