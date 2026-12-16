"""Native GLFW/MuJoCo viewer for the Microduck chick costume simulation.

The window owns its input: movement is sampled from held keys each frame,
with no global hotkeys and no persistent velocity command after focus loss.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Any

import glfw
import mujoco
import numpy as np
from PIL import Image

from duck_controls import HELP_LINES, velocity_from_keys


_MOVEMENT_KEYS = {
    glfw.KEY_W: "w",
    glfw.KEY_S: "s",
    glfw.KEY_A: "a",
    glfw.KEY_D: "d",
    glfw.KEY_Q: "q",
    glfw.KEY_E: "e",
    glfw.KEY_UP: "up",
    glfw.KEY_DOWN: "down",
    glfw.KEY_LEFT: "left",
    glfw.KEY_RIGHT: "right",
    glfw.KEY_SPACE: "space",
}
_ZERO_COMMAND = (0.0, 0.0, 0.0)


def _save_frame(path: Path, viewport: Any, context: Any) -> None:
    """Save the actual OpenGL back buffer, including the viewer overlays."""
    pixels = np.empty((viewport.height, viewport.width, 3), dtype=np.uint8)
    mujoco.mjr_readPixels(pixels, None, viewport, context)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.flipud(pixels)).save(path)


def run(sim: Any, *, max_frames: int | None = None, screenshot: str | Path | None = None,
        demo: bool = False) -> int:
    """Display ``sim`` until Escape/window close, or ``max_frames`` renders.

    ``sim`` supplies model, data, control_dt, step((vx, vy, yaw_rate)),
    reset(), and uprightness(). Return the number of rendered frames.
    ``screenshot`` captures the last rendered frame before the window closes.
    """
    if max_frames is not None and max_frames < 1:
        raise ValueError("max_frames must be positive")
    control_dt = float(sim.control_dt)
    if not math.isfinite(control_dt) or control_dt <= 0:
        raise ValueError("sim.control_dt must be finite and positive")
    screenshot_path = Path(screenshot) if screenshot is not None else None
    if not glfw.init():
        raise RuntimeError("GLFW could not initialize the Windows graphics display")

    window = None
    context = None
    try:
        glfw.window_hint(glfw.SAMPLES, 4)
        glfw.window_hint(glfw.VISIBLE, glfw.TRUE)
        window = glfw.create_window(1280, 800, "Microduck - Chick Costume Physics", None, None)
        if window is None:
            raise RuntimeError("Could not create the Microduck OpenGL window")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        glfw.set_input_mode(window, glfw.STICKY_KEYS, glfw.FALSE)

        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        camera_height_offset = 0.055
        camera.distance = 0.60
        camera.azimuth = 135.0
        camera.elevation = -15.0
        camera.lookat[:] = sim.data.qpos[:3]
        camera.lookat[2] = max(float(camera.lookat[2]) + camera_height_offset, 0.10)
        options = mujoco.MjvOption()
        # Visibility alone changes: model masses, contacts and joints are untouched.
        # Group 0 is the floor; 1 original cosmetics; 2 mechanism; 3 contacts.
        # Costume and optional shark hood use groups 4 and 5 respectively.
        costume_visible = True
        hood_enabled = True
        options.geomgroup[1] = 0
        options.geomgroup[2] = 1
        options.geomgroup[3] = 0
        options.geomgroup[4] = 1
        options.geomgroup[5] = int(hood_enabled)
        options.sitegroup[:] = 0
        scene = mujoco.MjvScene(sim.model, maxgeom=max(10000, sim.model.ngeom + 1000))
        context = mujoco.MjrContext(sim.model, mujoco.mjtFontScale.mjFONTSCALE_100)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_WINDOW, context)

        focused = bool(glfw.get_window_attrib(window, glfw.FOCUSED))
        paused = False
        demo_enabled = bool(demo and sim.posture in ("tempo", "penguin"))
        demo_start = sim.data.time
        reset_requested = False
        posture_requested = False
        dragging = False
        last_cursor = glfw.get_cursor_pos(window)

        def on_focus(_window: Any, has_focus: int) -> None:
            nonlocal focused, dragging, reset_requested, posture_requested, demo_enabled
            focused = bool(has_focus)
            if not focused:
                dragging = False
                reset_requested = False
                posture_requested = False
                demo_enabled = False

        def on_key(_window: Any, key: int, _scancode: int, action: int, _mods: int) -> None:
            nonlocal paused, reset_requested, posture_requested, demo_enabled, demo_start
            nonlocal costume_visible, hood_enabled
            # GLFW repeat events cannot toggle pause/reset a second time.
            if not focused or action != glfw.PRESS:
                return
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            elif key == glfw.KEY_R:
                reset_requested = True
            elif key == glfw.KEY_P:
                paused = not paused
            elif key == glfw.KEY_C:
                posture_requested = True
            elif key == glfw.KEY_V:
                costume_visible = not costume_visible
                options.geomgroup[1] = int(not costume_visible)
                options.geomgroup[2] = 1
                options.geomgroup[4] = int(costume_visible)
                options.geomgroup[5] = int(costume_visible and hood_enabled)
            elif key == glfw.KEY_H:
                hood_enabled = not hood_enabled
                options.geomgroup[5] = int(costume_visible and hood_enabled)
            elif key == glfw.KEY_X:
                options.geomgroup[3] = int(not options.geomgroup[3])
            elif key == glfw.KEY_G and sim.posture in ("tempo", "penguin"):
                demo_enabled = not demo_enabled
                demo_start = sim.data.time
            elif key in (glfw.KEY_SPACE, glfw.KEY_W, glfw.KEY_UP, glfw.KEY_S, glfw.KEY_DOWN):
                demo_enabled = False

        def on_mouse_button(_window: Any, button: int, action: int, _mods: int) -> None:
            nonlocal dragging, last_cursor
            if button == glfw.MOUSE_BUTTON_LEFT:
                dragging = focused and action == glfw.PRESS
                last_cursor = glfw.get_cursor_pos(window)

        def on_cursor(_window: Any, x: float, y: float) -> None:
            nonlocal last_cursor
            dx, dy = x - last_cursor[0], y - last_cursor[1]
            last_cursor = (x, y)
            if focused and dragging:
                camera.azimuth = (camera.azimuth - dx * 0.3) % 360.0
                camera.elevation = float(np.clip(camera.elevation - dy * 0.3, -85.0, -5.0))

        def on_scroll(_window: Any, _xoffset: float, yoffset: float) -> None:
            if focused:
                camera.distance = float(np.clip(camera.distance * math.exp(-0.12 * yoffset), 0.22, 8.0))

        glfw.set_window_focus_callback(window, on_focus)
        glfw.set_key_callback(window, on_key)
        glfw.set_mouse_button_callback(window, on_mouse_button)
        glfw.set_cursor_pos_callback(window, on_cursor)
        glfw.set_scroll_callback(window, on_scroll)

        frames = 0
        accumulator = 0.0
        previous_time = time.perf_counter()
        ratio_start = previous_time
        ratio_sim_seconds = 0.0
        realtime_ratio = 1.0
        render_dt = 1.0 / 60.0
        max_catchup_steps = 5
        walking_help = "\n".join(HELP_LINES)

        while True:
            frame_start = time.perf_counter()
            elapsed = max(0.0, frame_start - previous_time)
            previous_time = frame_start
            glfw.poll_events()
            closing = bool(glfw.window_should_close(window))
            focused = bool(glfw.get_window_attrib(window, glfw.FOCUSED))
            held = {
                name for key, name in _MOVEMENT_KEYS.items()
                if focused and glfw.get_key(window, key) == glfw.PRESS
            }
            command = _ZERO_COMMAND
            if focused and not paused and not closing:
                if sim.posture == "walk":
                    command = velocity_from_keys(held)
                elif sim.posture in ("tempo", "penguin"):
                    # Unvalidated reverse/turn commands must not start forward walking.
                    moving = bool(held & {"w", "up"}) and not bool(held & {"space", "s", "down"})
                    if demo_enabled and not bool(held & {"space", "s", "down"}):
                        moving = 2.0 <= (sim.data.time - demo_start) % 12.0 < 8.0
                    if moving:
                        command = (0.4, 0.0, 0.0)

            if reset_requested or posture_requested:
                if posture_requested:
                    modes = sim.postures
                    sim.set_posture(modes[(modes.index(sim.posture) + 1) % len(modes)])
                else:
                    sim.reset()
                reset_requested = False
                posture_requested = False
                demo_enabled = False
                accumulator = 0.0
                command = _ZERO_COMMAND
                camera.lookat[:] = sim.data.qpos[:3]
                camera.lookat[2] = max(float(camera.lookat[2]) + camera_height_offset, 0.10)
            elif paused or closing:
                accumulator = 0.0
            else:
                # Bound work after window moves, breakpoints, or slow frames.
                accumulator = min(accumulator + elapsed, max_catchup_steps * control_dt)
                for _ in range(max_catchup_steps):
                    if accumulator + 1e-12 < control_dt:
                        break
                    sim.step(command)
                    accumulator = max(0.0, accumulator - control_dt)
                    ratio_sim_seconds += control_dt

            target = np.array(sim.data.qpos[:3], dtype=float)
            target[2] = max(float(target[2]) + camera_height_offset, 0.10)
            camera.lookat[:] += (target - camera.lookat) * (1.0 - math.exp(-8.0 * min(elapsed, 0.1)))
            ratio_elapsed = frame_start - ratio_start
            if ratio_elapsed >= 0.5:
                realtime_ratio = ratio_sim_seconds / ratio_elapsed
                ratio_start = frame_start
                ratio_sim_seconds = 0.0

            width, height = glfw.get_framebuffer_size(window)
            if width <= 0 or height <= 0:
                if closing:
                    break
                # Minimized windows need no rendering, but retain event handling.
                time.sleep(render_dt)
                continue

            viewport = mujoco.MjrRect(0, 0, width, height)
            mujoco.mjv_updateScene(
                sim.model, sim.data, options, None, camera,
                mujoco.mjtCatBit.mjCAT_ALL, scene,
            )
            mujoco.mjr_render(viewport, scene, context)
            if paused:
                state = "PAUSED  |  P to resume"
            elif not focused:
                state = ("WINDOW INACTIVE  |  crouch held" if sim.posture == "crouch"
                         else "WINDOW INACTIVE  |  movement stopped")
            elif sim.uprightness() < 0.45:
                state = "OFF BALANCE  |  R to reset"
            elif sim.posture == "tempo":
                state = "CHICK WALK  |  " + ("AUTO DEMO" if demo_enabled else "W: forward | G: demo")
            elif sim.posture == "penguin":
                state = "PENGUIN GAIT  |  " + ("AUTO DEMO" if demo_enabled else "W: forward | G: demo")
            elif sim.posture == "crouch":
                state = "CROUCH HOLD  |  C to switch to chick walk"
            else:
                state = "WALKING MODE  |  hold keys to walk"
            if sim.posture == "tempo":
                help_text = ("W / Up: chick-style short steps | Release / Space: stop\n"
                             "G: auto demo on / off | C: original walking + reset\n"
                             "R: reset | Esc: quit")
                control_status = "Chick style: ~3.3 cm / step | ~3.4 steps/s | Forward only"
            elif sim.posture == "penguin":
                help_text = ("W / Up: small forward steps | Release / Space: ease to stop\n"
                             "G: auto demo on / off | C: crouch hold + reset\n"
                             "R: reset | Esc: quit")
                control_status = f"Low forward gait | Trunk height {sim.data.qpos[2] * 100:.1f} cm"
            elif sim.posture == "crouch":
                help_text = "C: chick walk + reset\nR: restore crouch | Esc: quit"
                control_status = f"Crouch held | Trunk height {sim.data.qpos[2] * 100:.1f} cm"
            else:
                help_text = walking_help + "\nC: penguin gait + reset"
                control_status = (
                    f"Command: forward {command[0]:+.2f}  left {command[1]:+.2f} m/s  "
                    f"turn {command[2]:+.2f} rad/s"
                )
            help_text += (
                "\nV: costume / original | H: shark hood | X: contacts"
                "\nP: pause / resume | Mouse drag: orbit | Scroll: zoom"
            )
            title = (
                "CHICK COSTUME / MICRODUCK\n"
                "Visual outfit only: original mass + contacts\n"
                f"{state}\n"
                f"Time {sim.data.time:6.1f} s  |  Realtime {realtime_ratio:.2f}x\n"
                f"{control_status}\n"
                f"View: {'COSTUME' if costume_visible else 'ORIGINAL MECHANISM'}"
                f" | Hood: {'ON' if costume_visible and hood_enabled else 'OFF'}"
            )
            mujoco.mjr_overlay(
                mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                viewport, title, "", context,
            )
            mujoco.mjr_overlay(
                mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                viewport, help_text, "", context,
            )
            frames += 1
            done = closing or (max_frames is not None and frames >= max_frames)
            if done and screenshot_path is not None:
                _save_frame(screenshot_path, viewport, context)
            glfw.swap_buffers(window)
            if done:
                break
            remaining = render_dt - (time.perf_counter() - frame_start)
            if remaining > 0:
                time.sleep(remaining)
        return frames
    finally:
        # Free MuJoCo's GL resources while the GLFW context is still current.
        try:
            if context is not None:
                context.free()
        finally:
            if window is not None:
                glfw.destroy_window(window)
            glfw.terminate()
