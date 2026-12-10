#!/usr/bin/env python3
"""Start the upstream Realm controller (scripts/multi_navigation.py) unchanged, optionally with
a baseline/ablation patched in at runtime (no upstream file is modified):

  realm      upstream code as-is (LoS-distance fusion = min(d_ij, d_ji), MST topology if enabled)
  softmin    LoS-distance fusion replaced by Softmin (the fusion baseline of the paper, Fig. 5;
             this is upstream's commented-out "Method 1", beta = /beta_relax)
  eq6        LoS-distance fusion = weighted sum of the paper's Eq. (6) (upstream commented-out code, c=3)
  noconn     no connectivity control: connectivity gradient forced to zero, robots only follow
             their FAR-planner waypoints (naive multi-robot navigation baseline). The controller
             still evaluates the LoS graph, so it detects and reports team disconnection.
"""
import argparse
import faulthandler
import gc
import math
import os
import sys

import numpy as np

SCRIPTS = os.environ.get("REALM_SCRIPTS", "/los_ws/src/connectivity_exploration/scripts")
sys.path.insert(0, SCRIPTS)

ap = argparse.ArgumentParser()
ap.add_argument("--variant", default="realm", choices=["realm", "softmin", "eq6", "noconn"])
args, rest = ap.parse_known_args()
sys.argv = [sys.argv[0]] + rest

import multi_navigation as mn  # noqa: E402
from GeneralizedLaplacianWithSensitivity import GeneralizedLaplacian  # noqa: E402

if args.variant == "softmin":
    def symmetrize_softmin(self, d_los_ij, d_los_ji):
        b = self.beta_relax
        return -math.log(math.exp(-b * d_los_ij) + math.exp(-b * d_los_ji)) / b
    GeneralizedLaplacian.symmetrize_los_distance = symmetrize_softmin
elif args.variant == "eq6":
    def symmetrize_eq6(self, d_los_ij, d_los_ji):
        c = self.constant_c
        return (d_los_ij + c) * d_los_ji / (d_los_ij + d_los_ji + 2 * c) + \
               (d_los_ji + c) * d_los_ij / (d_los_ij + d_los_ji + 2 * c)
    GeneralizedLaplacian.symmetrize_los_distance = symmetrize_eq6
elif args.variant == "noconn":
    def zero_gradient(self, *a, **k):
        return 0.0, 0.0
    GeneralizedLaplacian.get_masked_gradient = zero_gradient

print(f"[variant] {args.variant}", flush=True)

if __name__ == "__main__":
    gc.collect()
    faulthandler.enable()
    np.seterr(all="raise")  # same as upstream __main__
    try:
        mn.main()
    except mn.rospy.ROSInterruptException:
        pass
