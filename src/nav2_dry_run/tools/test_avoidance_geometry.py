#!/usr/bin/env python3
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from nav2_dry_run.avoidance_geometry import (
    equivalent_ackermann_curvature,
    predict_first_collision,
    relative_to_global,
)

# Relative transform: yaw 0
x, y, yaw = relative_to_global(10.0, 20.0, 0.0, 1.0, 1.0, 0.0)
assert abs(x - 11.0) < 1e-9
assert abs(y - 21.0) < 1e-9
assert abs(yaw) < 1e-9

# Relative transform: yaw +90 deg. +X vehicle becomes +Y global.
x, y, _ = relative_to_global(0.0, 0.0, math.pi / 2.0, 1.0, 0.0, 0.0)
assert abs(x) < 1e-9
assert abs(y - 1.0) < 1e-9

# Straight road: obstacle 2 m ahead should collide within 2 m travel.
pred = predict_first_collision(
    [(2.0, 0.0)],
    curvature=0.0,
    horizon_m=2.0,
    sample_step_m=0.1,
    front_x_m=0.44,
    rear_x_m=-2.06,
    half_width_m=0.61,
    padding_m=0.10,
)
assert pred is not None
assert pred.travel_distance_m <= 2.0

# Close side obstacle must NOT trigger when driving straight.
pred = predict_first_collision(
    [(1.0, 1.2)],
    curvature=0.0,
    horizon_m=2.0,
    sample_step_m=0.1,
    front_x_m=0.44,
    rear_x_m=-2.06,
    half_width_m=0.61,
    padding_m=0.10,
)
assert pred is None

# Ackermann curvature sign.
k_left = equivalent_ackermann_curvature(0.20, 0.16, 1.74)
k_right = equivalent_ackermann_curvature(-0.16, -0.20, 1.74)
assert k_left > 0.0
assert k_right < 0.0

print("avoidance_geometry tests: OK")
