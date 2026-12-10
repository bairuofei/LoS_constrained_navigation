#!/usr/bin/env python3
"""Independent evaluator for the Realm demo (not part of upstream).

Subscribes to the ground-truth robot poses (/gazebo/model_states) and the controller's /lambda2,
and checks the paper's claim with *ground-truth geometry*: at every sample (2 Hz sim time) the graph
whose edges are robot pairs with (a) distance <= d_comm_max and (b) an unobstructed straight
segment w.r.t. the obstacles of the Gazebo world file must be connected.

Exits when the controller stops publishing /lambda2 (it stops after finishing the task or after it
detected a disconnection), or after --timeout seconds of wall time. Writes a JSON summary.
"""
import argparse
import json
import math
import sys
import time
import xml.etree.ElementTree as ET

import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float32

ap = argparse.ArgumentParser()
ap.add_argument("--world", required=True)
ap.add_argument("--task", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--timeout", type=float, default=420)
ap.add_argument("--stale", type=float, default=10.0, help="wall s without /lambda2 => controller stopped")
ap.add_argument("--d_comm", type=float, default=30.0)
ap.add_argument("--tol", type=float, default=1.5)
args, _ = ap.parse_known_args()


def load_obstacles(path):
    root = ET.parse(path).getroot()
    world = root.find("world")
    state_pose, state_scale = {}, {}
    st = world.find("state")
    if st is not None:
        for m in st.findall("model"):
            p = m.find("pose")
            if p is not None:
                state_pose[m.get("name")] = [float(v) for v in p.text.split()]
            s = m.find("scale")
            if s is not None:
                state_scale[m.get("name")] = [float(v) for v in s.text.split()]
    obs = []
    for m in world.findall("model"):
        name = m.get("name")
        if name == "ground_plane":
            continue
        pose = state_pose.get(name)
        if pose is None:
            p = m.find("pose")
            pose = [float(v) for v in p.text.split()] if p is not None else [0] * 6
        sc = state_scale.get(name, [1, 1, 1])
        for col in m.findall(".//collision"):
            cp = col.find("pose")
            cpose = [float(v) for v in cp.text.split()] if cp is not None and cp.text else [0] * 6
            yaw = pose[5]
            cx = pose[0] + math.cos(yaw) * cpose[0] - math.sin(yaw) * cpose[1]
            cy = pose[1] + math.sin(yaw) * cpose[0] + math.cos(yaw) * cpose[1]
            box = col.find(".//box/size")
            cyl = col.find(".//cylinder/radius")
            if box is not None:
                sx, sy, _ = [float(v) for v in box.text.split()]
                obs.append(("box", cx, cy, yaw + cpose[5], sx * sc[0] / 2, sy * sc[1] / 2))
            elif cyl is not None:
                obs.append(("cyl", cx, cy, float(cyl.text) * sc[0]))
    return obs


def seg_blocked(p, q, obs):
    for o in obs:
        if o[0] == "cyl":
            _, cx, cy, r = o
            dx, dy = q[0] - p[0], q[1] - p[1]
            L2 = dx * dx + dy * dy
            t = 0 if L2 == 0 else max(0, min(1, ((cx - p[0]) * dx + (cy - p[1]) * dy) / L2))
            if math.hypot(p[0] + t * dx - cx, p[1] + t * dy - cy) < r:
                return True
        else:
            _, cx, cy, yaw, hx, hy = o
            c, s = math.cos(-yaw), math.sin(-yaw)
            # transform segment into box frame, then slab test
            a = ((p[0] - cx) * c - (p[1] - cy) * s, (p[0] - cx) * s + (p[1] - cy) * c)
            b = ((q[0] - cx) * c - (q[1] - cy) * s, (q[0] - cx) * s + (q[1] - cy) * c)
            t0, t1 = 0.0, 1.0
            ok = True
            for k, h in ((0, hx), (1, hy)):
                d = b[k] - a[k]
                if abs(d) < 1e-12:
                    if abs(a[k]) > h:
                        ok = False
                        break
                else:
                    ta, tb = (-h - a[k]) / d, (h - a[k]) / d
                    t0, t1 = max(t0, min(ta, tb)), min(t1, max(ta, tb))
                    if t0 > t1:
                        ok = False
                        break
            if ok:
                return True
    return False


def connected(n, edges):
    seen, stack = {0}, [0]
    while stack:
        u = stack.pop()
        for a, b in edges:
            v = b if a == u else a if b == u else None
            if v is not None and v not in seen:
                seen.add(v)
                stack.append(v)
    return len(seen) == n


obs = load_obstacles(args.world)
task = yaml.safe_load(open(args.task))
targets = {r: tuple(task[f"robot_{r}"]["target_position"]) for r in task["robot_list"]}
N = len(task["robot_list"])

state = {"poses": None, "lambda2": [], "last_l2_wall": None}


def cb_models(msg):
    poses = {}
    for name, p in zip(msg.name, msg.pose):
        if name.startswith("robot_"):
            poses[int(name.split("_")[1]) - 1] = (p.position.x, p.position.y)
    if len(poses) == N:
        state["poses"] = poses


def cb_l2(msg):
    state["lambda2"].append(msg.data)
    state["last_l2_wall"] = time.time()


rospy.init_node("realm_monitor", anonymous=True)
rospy.Subscriber("/gazebo/model_states", ModelStates, cb_models, queue_size=1)
rospy.Subscriber("/lambda2", Float32, cb_l2, queue_size=100)
print(f"[monitor] {len(obs)} obstacle primitives loaded from {args.world}", flush=True)

samples, n_conn, n_edges_min = 0, 0, 99
first_disc = None
path_len = [0.0] * N
min_dist = [float('inf')] * N
last = None
t_wall0 = time.time()
t_sim_start = None
reason = "timeout"
while not rospy.is_shutdown():
    if time.time() - t_wall0 > args.timeout:
        break
    if state["last_l2_wall"] is not None and time.time() - state["last_l2_wall"] > args.stale:
        reason = "controller_stopped"
        break
    poses = state["poses"]
    if poses is not None and state["last_l2_wall"] is not None:  # controller is moving robots
        if t_sim_start is None:
            t_sim_start = rospy.get_time()
        edges = []
        for i in range(N):
            for j in range(i + 1, N):
                if math.dist(poses[i], poses[j]) <= args.d_comm and not seg_blocked(poses[i], poses[j], obs):
                    edges.append((i, j))
        samples += 1
        n_edges_min = min(n_edges_min, len(edges))
        if connected(N, edges):
            n_conn += 1
        elif first_disc is None:
            first_disc = round(rospy.get_time() - t_sim_start, 1)
        if last is not None:
            for r in range(N):
                path_len[r] += math.dist(last[r], poses[r])
        last = dict(poses)
        for r in range(N):
            min_dist[r] = min(min_dist[r], math.dist(poses[r], targets[r]))
        if samples % 20 == 0:
            l2 = state["lambda2"][-1] if state["lambda2"] else float("nan")
            print(f"[monitor] t={rospy.get_time() - t_sim_start:6.1f}s lambda2={l2:.4f} "
                  f"gt-LoS-edges={len(edges)} connected={connected(N, edges)} "
                  f"pos=" + " ".join(f"({poses[r][0]:.1f},{poses[r][1]:.1f})" for r in range(N)), flush=True)
    try:
        rospy.sleep(0.5)
    except rospy.ROSInterruptException:
        break

final = state["poses"] or {}
dists = [math.dist(final[r], targets[r]) if r in final else None for r in range(N)]
l2 = state["lambda2"]
summary = {
    "end_reason": reason,
    "sim_time_s": round(rospy.get_time() - t_sim_start, 1) if t_sim_start else None,
    "samples": samples,
    "gt_los_connected_fraction": round(n_conn / samples, 4) if samples else None,
    "gt_first_disconnection_s": first_disc,
    "gt_min_los_edges": n_edges_min if samples else None,
    "lambda2_count": len(l2),
    "lambda2_min": round(min(l2), 5) if l2 else None,
    "lambda2_mean": round(sum(l2) / len(l2), 5) if l2 else None,
    "final_dist_to_target": [round(d, 2) if d is not None else None for d in dists],
    "robots_at_target_end": sum(1 for d in dists if d is not None and d < args.tol),
    "robots_reached_target": sum(1 for d in min_dist if d < args.tol),
    "min_dist_to_target": [round(d, 2) for d in min_dist],
    "path_length_m": [round(p, 1) for p in path_len],
}
json.dump(summary, open(args.out, "w"), indent=1)
print("[monitor] SUMMARY " + json.dumps(summary), flush=True)
sys.exit(0)
