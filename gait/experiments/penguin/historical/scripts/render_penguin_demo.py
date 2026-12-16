"""Render an actual simulated low walking clip to artifacts/penguin-walk.gif."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mujoco
import numpy as np
from PIL import Image
from duck_sim import ROOT, Simulation


def main():
    sim = Simulation(posture="penguin")
    for _ in range(100):
        sim.step()
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance = 0.55
    camera.azimuth = 135
    camera.elevation = -16
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    option.sitegroup[:] = 0
    frames = []
    with mujoco.Renderer(sim.model, height=400, width=640) as renderer:
        # 8 seconds, 25 fps: start, low steps, and return to held low posture.
        for i in range(200):
            command = (0.4, 0, 0) if i < 150 else (0, 0, 0)
            sim.step(command)
            sim.step(command)
            camera.lookat[:] = sim.data.qpos[:3]
            camera.lookat[2] += 0.035
            renderer.update_scene(sim.data, camera=camera, scene_option=option)
            frame = Image.fromarray(renderer.render().copy())
            frames.append(frame)
            if i == 100:
                frame.save(ROOT / "artifacts/penguin-walk.png")
    output = ROOT / "artifacts/penguin-walk.gif"
    frames[0].save(output, save_all=True, append_images=frames[1:],
                   duration=40, loop=0, optimize=False)
    print(output)


if __name__ == "__main__":
    main()
