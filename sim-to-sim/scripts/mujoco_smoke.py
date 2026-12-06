import os
from pathlib import Path

import mujoco
import numpy as np

scene = Path(os.environ["MUJOCO_A0509_ROOT"]) / "scene.xml"
output = Path(os.environ["DATA_DIR"]) / "raw/mujoco/smoke"
output.mkdir(parents=True, exist_ok=True)

model = mujoco.MjModel.from_xml_path(str(scene))
data = mujoco.MjData(model)

print("===== Model Information =====")
print("MuJoCo:", mujoco.__version__)
print("Scene:", scene)
print("Bodies:", model.nbody)
print("Joints:", model.njnt)
print("Actuators:", model.nu)
print("Cameras:", model.ncam)
print("Timestep:", model.opt.timestep)
print("Physics Hz:", 1 / model.opt.timestep)

objects = [
    ("Joints", model.njnt, mujoco.mjtObj.mjOBJ_JOINT),
    ("Actuators", model.nu, mujoco.mjtObj.mjOBJ_ACTUATOR),
    ("Cameras", model.ncam, mujoco.mjtObj.mjOBJ_CAMERA),
    ("Sites", model.nsite, mujoco.mjtObj.mjOBJ_SITE),
]

for title, count, obj_type in objects:
    print(f"\n===== {title} =====")
    for i in range(count):
        print(i, mujoco.mj_id2name(model, obj_type, i))

mujoco.mj_forward(model, data)

print("\nInitial qpos:", data.qpos.copy())

with mujoco.Renderer(
    model, height=480, width=640
) as renderer:
    renderer.update_scene(data)
    rgb = renderer.render().copy()

    assert rgb.shape == (480, 640, 3)
    assert np.std(rgb) > 0

    np.save(output / "rgb.npy", rgb)

    print("\nRGB shape:", rgb.shape)
    print("Pixel std:", np.std(rgb))
    print("Rendering: PASS")

    try:
        from PIL import Image
        Image.fromarray(rgb).save(output / "rgb.png")
        print("Image saved:", output / "rgb.png")
    except ImportError:
        print("Pillow unavailable; RGB saved as NPY.")

for _ in range(100):
    mujoco.mj_step(model, data)

assert np.all(np.isfinite(data.qpos))
assert np.all(np.isfinite(data.qvel))

print("\nFinal qpos:", data.qpos.copy())
print("Simulation time:", data.time)
print("Physics: PASS")
print("Basic smoke test: PASS")
