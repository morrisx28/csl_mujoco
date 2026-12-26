"""Hold the Pro home pose with the stock torque actuators."""
import argparse
import time
from pathlib import Path

import mujoco as mj
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="run a 30 s standing test")
    args = parser.parse_args()
    model = mj.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("home").id)
    mj.mj_forward(model, data)

    # Motor order is FL, FR, RL, RR. The body tree starts with FR.
    joints = model.actuator_trnid[:, 0]
    q = model.jnt_qposadr[joints]
    v = model.jnt_dofadr[joints]
    target = data.qpos[q].copy()
    feet = [model.geom(leg + "_Foot_collision").id for leg in ("FL", "FR", "RL", "RR")]
    # Approximate static load sharing at home, then correct with PD feedback.
    bias = data.qfrc_bias.copy()
    jac = np.empty((3, model.nv))
    for foot in feet:
        mj.mj_jacGeom(model, data, jac, None, foot)
        bias -= jac[2] * data.qfrc_bias[2] / 4

    def step():
        data.ctrl[:] = bias[v] + 65 * (target - data.qpos[q]) - 2 * data.qvel[v]
        mj.mj_step(model, data)

    if args.headless:
        floor = model.geom("floor").id
        for _ in range(round(30 / model.opt.timestep)):
            step()
            if not np.isfinite(data.qpos).all() or abs(data.qpos[2] - model.qpos0[2]) > 0.02:
                raise RuntimeError("Unstable base height")
            if data.time > 1:
                contacts = {tuple(sorted(c.geom)) for c in data.contact}
                if any(tuple(sorted((floor, foot))) not in contacts for foot in feet):
                    raise RuntimeError("Lost foot contact")
        print(f"{data.time:.1f} s, base height {data.qpos[2]:.5f} m, all feet supported")
        return

    import mujoco.viewer as viewer

    with viewer.launch_passive(model, data) as window:
        while window.is_running():
            start = time.monotonic()
            step()
            window.sync()
            time.sleep(max(0, model.opt.timestep - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
