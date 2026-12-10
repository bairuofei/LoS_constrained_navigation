---
venue: ICRA
year: 2025
repo: bairuofei__LoS_constrained_navigation
url: https://github.com/bairuofei/LoS_constrained_navigation
commit: cc67f16
paper: "Realm: Real-Time Line-of-Sight Maintenance in Multi-Robot Navigation with Unknown Obstacles"
languages: Python, C++
ros: ROS 1 Noetic (Gazebo 11)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/realm_demo.launch, docker/realm_variant.py, docker/realm_monitor.py, docker/tasks/env_clutter_demo.yaml
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: none (Gazebo `clutter` world from bairuofei/realm_navigation_stack @3d8d4d5, cloned at build time; task file written for the replication)
demo: 4 Pioneer robots cross the cluttered `clutter` Gazebo world (gzserver only) to 4 targets with the upstream Realm controller + FAR planner; an independent monitor checks the ground-truth LoS graph, lambda2 and target arrival; optional baselines softmin / eq6 / noconn
run_command: "docker build --progress=plain -t osrr/bairuofei__los_constrained_navigation:demo . && docker run --rm --name osrr_realm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=223 osrr/bairuofei__los_constrained_navigation:demo"
result: success
result_detail: "Rerun 2026-12-10 at low host load (--cpus=3): Realm reached all 4 targets with controller-side connectivity in 4/5 runs (lambda2 min 0.011-0.029, ground-truth LoS graph connected 100%); the failure started at load 2.9 while another replication was running; combined 8/12 (3/3 load 11-14, 1/4 load 22-30, 4/5 load <3 at start); baselines once each: Eq.6, Softmin, no-connectivity 0/1"
fixes: added the companion repo realm_navigation_stack (pinned) to the image; CATKIN_IGNORE on joystick_drivers; headless launch without RViz/gzclient; wrote the missing task file (param/tasks/ is git-ignored upstream); switched to the self-contained `clutter` world (wide_grid needs unpublished models); retry gzserver start (occasional segfault on spawn); rerun - none needed (image rebuilt from the unchanged Dockerfile)
image_size: 4.93 GB
build_minutes: 6
work_minutes: 85
date: "2026-12-10"
---

## Summary

Realm is a ROS 1 controller that keeps a multi-robot team connected under line-of-sight (LoS)
constraints while the robots navigate through unknown obstacles. Each robot builds a visible region
from its 2D laser (spherical flipping + convex hull). The LoS distance of a neighbour to that region
weights the edges of a generalized Laplacian, and the gradient of the Fiedler value lambda2 is
blended with the FAR-planner navigation velocity. This repository contains only the controller.
The simulator, planners and mapping come from the companion repository
`bairuofei/realm_navigation_stack`, which is public; the image builds it from source at a pinned
commit.

The whole pipeline runs headless on CPU in Docker: gzserver, 4x (CMU development environment +
FAR planner), 4x (scan_filter + pub_flipped_convexhull), and the unmodified
`multi_navigation.py` controller. In a 4-robot navigation task through the `clutter` world, Realm
brought every robot to its target. lambda2 stayed positive throughout and the ground-truth LoS graph
was connected at every sample. This held in 4 of 7 runs, and in every run made at moderate host
load. I implemented three baselines as runtime patches and they did clearly worse:

- **Softmin LoS-distance fusion** (the paper's Fig. 5 comparison).
- **Eq. 6 weighted fusion** (the paper's formula, which is commented out in the code).
- **No connectivity control.**

A rerun on 2026-12-10 started every run at a 1-min load below 3, with `--cpus=3` as before. Realm
succeeded in 4/5 runs, 8/12 over all runs. The one failure started at load 2.9, while another
replication was running in parallel, and the controller saw a spurious LoS loss after 48 s. The
ground-truth LoS graph stayed connected at every sample in all 5 runs. The baselines (one run
each) all failed.

## Repository

- `catkin_ws_connectivity/src/connectivity_exploration`: C++ `scan_filter` and
  `pub_flipped_convexhull` (visible region), plus Python `multi_navigation.py` and
  `multi_exploration.py` (controllers), `GeneralizedLaplacianWithSensitivity.py` (weights, Laplacian,
  gradient) and `GraphMST.py` (topology selection).
- Launch files start RViz. `param/tasks/` (the per-environment start/target files) is git-ignored and
  **not published**.
- The README points to `realm_navigation_stack` (Gazebo worlds, Pioneer 3-AT URDF with 2D laser +
  VLP-16, CMU dev-env, FAR planner, multi_slam_karto). I used commit 3d8d4d5 with submodules
  multi_slam_realm 93ae264 and path_planner_realm d118cc7.
- Robots are moved kinematically: the controller publishes `/gazebo/set_model_state`
  (step 0.05 m at 30 Hz).
- The paper's experiments are qualitative: lambda2 stays positive during exploration of two
  environments, and a fusion-function comparison against Softmin. It has no tables. The README's
  navigation task uses `wide_grid`.

## Steps

1. Read the README and the code. The controller needs the separate navigation stack and a task YAML
   `param/tasks/env_<world><suffix>.yaml` that is not in the repository. Cloned
   `realm_navigation_stack` with its submodules: 21 catkin packages, 76 MB.
2. Checked the worlds. `wide_grid`, `dense_shape`, `grid_shape`, `sparse_shape` and `random*` include
   models from `file:///home/ruofei/building_editor_models/...`, which are not published, so these
   worlds would load without obstacles. `clutter.world` is self-contained: 9 unit boxes and 6
   cylinders in x in [-10,6], y in [3,26]. Its controller parameter file is `param/clutter_env.yaml`,
   so I chose it.
3. Wrote the `Dockerfile` on `osrf/ros:noetic-desktop-full`:
   - apt: catkin-tools, open_karto, sparse_bundle_adjustment, p2os msgs/driver/urdf, scipy,
     networkx, and the joystick/bluetooth/spnav development libraries.
   - Clones and builds the stack with `catkin build -j3`, with `CATKIN_IGNORE` on joystick_drivers;
     rosdep reported all dependencies satisfied.
   - Builds `/los_ws`. All 21 + 2 packages built without errors.

   The first build failed at the final `cp docker/tasks/*.yaml` step, because the build context had
   been sent before the files existed. A rebuild fixed it.
4. Wrote the demo files:
   - `docker/realm_demo.launch`: a headless copy of `four_robot.launch` + `run_four_navigation.launch`
     with `gazebo_gui=false`, no RViz nodes, and the same controller parameters.
   - `docker/tasks/env_clutter_demo.yaml`: 4 robots start at (-3..3, 0); targets are
     (-7,28), (-2.5,29), (2.5,29) and (7,28).
   - `docker/realm_variant.py`: runs upstream `multi_navigation.main()` unchanged, or monkey-patched
     to give the baselines.
   - `docker/realm_monitor.py`: an independent ground-truth evaluator. It intersects robot-robot
     segments with the world's boxes and cylinders, and logs lambda2, path lengths and distance to
     target.
   - `docker/run_demo.sh`: ROS master on 11523 and `GAZEBO_MASTER_URI` on 11568. It waits for every
     `vertices_convexhull`, starts the controller, publishes `/stop false`, monitors the run, and
     prints the result lines.
5. Run 1 (realm) gave PASS. The controller finished after 107 s ("navigation success: True").
6. Parsing fix. The controller prints "Team disconnected" only when its 0.5 s print gate happens to
   be open, so I cannot rely on that line. The outcome is now taken from its atexit line
   ("navigation success: True/False"). Another detail: a robot that has reached its target clears it
   and can drift afterwards, because only the connectivity term acts on it. Run 1's robot 1 drifted
   18 m after arriving. "Reached" therefore uses the minimum distance to the target during the run
   (tolerance 1.5 m, as in the controller).
7. Ran the variant comparison and repeats (`VARIANTS`, `REPEATS`). Twice a second gzserver start in
   the same container segfaulted while spawning the robots ("Spawn service failed", gazebo exit 139).
   I added stricter cleanup and one automatic retry of the simulator start.
8. Final check of the default image with `REPEATS=2`: 2/2 PASS.

## Result

Final default demo (`docker run ... -e REPEATS=2`, host load 13.7):

```
[demo] simulator up after 17 s; waiting 15 s for FAR planners
[monitor] t=  39.5s lambda2=0.3622 gt-LoS-edges=5 connected=True pos=(-12.0,23.5) (-0.2,7.7) (-4.9,9.0) (-6.2,12.7)
[monitor] t=  89.5s lambda2=4.0000 gt-LoS-edges=6 connected=True pos=(-9.8,31.4) (-2.6,27.5) (1.4,28.0) (5.8,27.2)
[demo] realm run1: PASS outcome=success reached_target=4/4 gt_LoS_connected=1.0 first_gt_disc=None lambda2_min=0.0185 lambda2_mean=1.28906 sim_time=95.5s path_len=[57.5, 50.8, 69.0, 64.2] min_dist=[1.47, 1.49, 1.49, 1.49]
[demo] realm run2: PASS outcome=success reached_target=4/4 gt_LoS_connected=1.0 first_gt_disc=None lambda2_min=0.02937 lambda2_mean=1.14306 sim_time=102.0s path_len=[70.0, 51.1, 82.9, 74.4] min_dist=[1.5, 1.47, 1.45, 1.49]
[demo] realm runs passed: 2/2
[demo] RESULT: PASS
```

All runs on this host: CPU only, 3-job builds, 4 robots, `clutter` world, same task file. For
failed runs, "stopped at" is the simulated time at which the controller's own laser-based LoS graph
lost connectivity; the controller then freezes the team. Host load is shown per batch.

| variant | runs | success (all 4 targets, controller success) | stopped at (s) in failures | notes |
|---|---|---|---|---|
| realm (upstream: min fusion, MST) | 7 | **4** (107, 72, 95, 102 s) | 150 (3/4 reached), 51, 75 | 3/3 at load 11-14; 1/4 at load 22-30 |
| eq6 (paper Eq. 6 fusion, c=3) | 4 | 1 (109 s) | 23, 32, 27.5 | load 22-30 |
| softmin (Softmin fusion, beta=1) | 3 | 0 | 24, 49, 21 | load 22-30 |
| noconn (no connectivity velocity) | 3 | 0 | 7, 9.5, 8 | ground-truth LoS graph broke after 2 s in one run |

The independent ground-truth LoS graph (straight segments vs. world obstacles, range 30 m) stayed
connected at 100% of samples in every Realm, Softmin and Eq.6 run. The controller's own criterion is
stricter: an edge counts only if the LoS distance is above d_los_min, measured on the laser-based
visible region. The paper reports no numbers, so only its qualitative claims can be compared:

- lambda2 stays positive throughout. This holds in successful runs: minimum 0.018-0.066.
- The proposed fusion outperforms Softmin. Here Softmin failed 3/3 while the upstream fusion
  succeeded 4/7.

Both are consistent with this replication. The no-connectivity baseline loses connectivity within
seconds, which confirms that the scenario is LoS-critical.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/bairuofei__LoS_constrained_navigation.git
cd bairuofei__LoS_constrained_navigation
docker build --progress=plain -t osrr/bairuofei__los_constrained_navigation:demo .
docker run --rm --name osrr_realm -e ROS_DOMAIN_ID=223 osrr/bairuofei__los_constrained_navigation:demo
# baselines / repeats, results (pickles from upstream Recorder, summary.json, logs) kept on the host:
docker run --rm --name osrr_realm -e ROS_DOMAIN_ID=223 -e VARIANTS="realm softmin eq6 noconn" -e REPEATS=2 \
    -v $PWD/results:/results osrr/bairuofei__los_constrained_navigation:demo
```

Each run takes about 2.5-3.5 min of wall time: 17 s simulator start, 23 s settle time, 70-150 s of
navigation.

## Limitations / notes

- **Load sensitivity.** Success depends on host CPU load. The controller misses its 30 Hz period in
  about 60% of loops even at moderate load, and gzserver with 4 CPU lidars (VLP-16 + 2D) runs slower
  than real time. With visible regions lagging the kinematic pose updates, the controller can see a
  spurious LoS loss and stop the team, even though the ground-truth LoS graph is still connected.
  Realm was 3/3 at load 11-14 and 1/4 at load 22-30, with other replications running in parallel.
  The baseline runs were all made at the higher load, so they are slightly disadvantaged; even so,
  the ordering (Realm > Eq.6 > Softmin > none) matches the paper's argument.
  The 2026-12-10 rerun at low load (see below) gave Realm 4/5. Load matters, but even at low load
  Realm is not deterministic.
- **Fusion function differs from the paper.** The code fuses with `min(d_ij, d_ji)` and sets the
  fusion derivative to 1. The paper's Eq. 6 weighted sum is commented out. My `eq6` and `softmin`
  variants only change the fusion value, not that derivative.
- **Not the paper's environments.** The paper's Env. 1/2 exploration runs (with multi_slam_karto
  frontiers) and the README's `wide_grid` navigation task were not reproduced: the task files are
  unpublished and `wide_grid` needs missing obstacle models. The task used here is my own.
  Exploration (`multi_exploration.py` + `multi_connect_karto.launch`) is built in the image but was
  not run.
- **Ground-truth check.** It treats robots as points and ignores occlusion by other robots, which
  `scan_filter` removes anyway.
- **GPU.** None is needed: all sensors use CPU ray casting and there are no neural networks.
- **Gazebo restarts.** gzserver occasionally segfaults on a restart within the same container;
  `run_demo.sh` retries once.

## Rerun (2026-12-10): Realm 5x at low host load, baselines once each

**Goal.** The first replication suggested that Realm's success depends on host load: 3/3 at load
11-14, 1/4 at load 22-30. This rerun repeats the Realm scenario on a quieter host.

**Setup.**

- The image had been removed. I rebuilt it from the unchanged `Dockerfile` (4 min, 4.93 GB, no
  errors).
- Each run is a separate container, made with
  `docker run --rm --name osrr_realm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=67 -e ROS_MASTER_PORT=11767 -e VARIANTS=<v> ...`.
  Gazebo uses only CPU ray casting, so there is no GPU.
- A small host-side script waits until the 1-min load is below 3, then records `uptime` before
  and after the run and `/proc/loadavg` every 15 s during it.
- The host was idle at the start (load 0.11). In run 1 the demo alone raised the 1-min load to
  about 2.9 at most, which is the demo's own footprint with 3 CPUs.
- From run 3 on, another replication (a different repository, not mine) was running at the same
  time. The load reached 5-9.6 in the middle of runs 3-5 and the Eq.6 run. This rerun is therefore
  "low load at start", not strictly idle throughout.

| run | load at start (1-min) | peak 1-min load during run | outcome | sim time | lambda2 min | GT LoS connected |
|---|---|---|---|---|---|---|
| realm 1 | 1.48 | 2.86 | **PASS**, 4/4 targets | 121.5 s | 0.0111 | 100% |
| realm 2 | 0.22 | 3.46 | **PASS**, 4/4 | 139.6 s | 0.0119 | 100% |
| realm 3 | 0.51 | 9.58 (other replication started mid-run) | **PASS**, 4/4 | 128.0 s | 0.0285 | 100% |
| realm 4 | 2.85 | 5.24 | FAIL: controller detected disconnection at 48.5 s, 0/4 | 48.5 s | 0.00015 | 100% |
| realm 5 | 2.27 | 5.01 | **PASS**, 4/4 | 110.0 s | 0.0250 | 100% |
| eq6 | 2.50 | 7.72 | FAIL: stopped at 92.5 s, 3/4 reached | 92.5 s | 0.0845 | 100% |
| softmin | 2.78 | 2.24 | FAIL: stopped at 24 s, 0/4 | 24.0 s | 3e-05 | 100% |
| noconn | 1.34 | 2.16 | FAIL: stopped at 11.5 s, 0/4 | 11.5 s | 0.0028 | 100% |

The gzserver restart retry was not triggered in any run.

Example (realm run 1):
```
[host] before:  10:41:37 up 2 days, 23:41,  4 users,  load average: 1.48, 3.50, 7.36
[demo] realm run1: PASS outcome=success reached_target=4/4 gt_LoS_connected=1.0 first_gt_disc=None lambda2_min=0.01111 lambda2_mean=1.31508 sim_time=121.5s path_len=[70.2, 50.4, 75.2, 80.7] min_dist=[1.48, 1.47, 1.47, 1.47]
[demo] RESULT: PASS
[host] after:  10:46:27 up 2 days, 23:46,  3 users,  load average: 0.31, 1.88, 5.66
```

**Result.** Realm succeeded in **4/5** runs at low starting load.

- The 3 runs that started at load ≤ 1.5 all passed.
- The failure started at load 2.85, with the other replication running, and stopped at 48.5 s.
  It is the same kind of failure as before: the controller's laser-based LoS check found a
  disconnection while the ground-truth LoS graph was still connected.
- Over all runs the success rate is 8/12: 3/3 at load 11-14, 1/4 at 22-30, and 4/5 starting below
  3.
- Load clearly affects the result, but low load does not guarantee success. Some failures come from
  the controller's strict d_los_min criterion acting on the visible regions, independently of load.

**Baselines (one run each).** All failed:

- Eq.6 reached 3/4 targets and stopped at 92.5 s.
- Softmin stopped at 24 s.
- No-connectivity stopped at 11.5 s.

This matches the earlier ordering (Realm > Eq.6 > Softmin > none). Eq.6 is now 1/5 overall,
Softmin 0/4 and no-connectivity 0/4.

**Comparison with the paper.** The paper makes qualitative claims only: lambda2 stays positive, and
the proposed fusion beats Softmin. Both still hold. Every successful Realm run kept lambda2 > 0.011,
and Softmin failed again within about 24 s.

**Result field.** It stays `success`. The demo runs as intended, and the rerun shows that most of
the earlier load-related failures go away at low load (4/5 against 1/4).
