# Little White V3 Pro

Open `scene.xml` for the floating-base robot and ground. The reset pose and
`home` keyframe both place the base at 0.31723 m with each leg at
(hip, thigh, calf) = (0, 0.65, -1.35) rad. The XML retains V3 torque motors.
Running the scene without a controller will let the robot fall.

To hold the pose with gravity and contact load compensation plus PD feedback,
install the Python packages `mujoco` and `numpy`, then run from this directory:

```sh
python stand.py --headless  # 30-second check
python stand.py             # interactive viewer, use mjpython on macOS
```

The MJCF preserves V3 hip and thigh ranges, sensor names and motor order
(FL, FR, RL, RR). The body tree starts with FR. Joint reference angles and
body rotations are paired so joint readings match the URDF at reset and
throughout the calf range. The source URDF retains its own per-leg hip and
thigh limits. The straight calf reference is outside the physical range.

| Fusion (deg) | Calf (deg) |
| --- | --- |
| -165 | 0 (reference only) |
| -120 | -45 |
| 0 | -165 |

The Pro geometry uses 20 mm spherical foot contacts. Masses are inherited
from V3, leg inertias are estimated from geometry, and collisions use
simplified primitives. The controller is a simulation example only.
