# Copyright (C) 2020-2026 Motphys Technology Co., Ltd. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================

"""Run with uv run python examples/bench/sdf_screw/screw_mj.py."""

import time
from pathlib import Path

import glfw
import mujoco as mj

SCENE = Path(__file__).resolve().parents[2] / "assets/sdf/scraw/scene_freejoint_sdf_mj.xml"


def run(window, model, context):
    data = mj.MjData(model)
    key = model.key("upper_spin_down")
    parts = [model.body(name).id for name in ("a_bolt", "b_steel_nut", "b_brass_nut")]
    sdf = model.geom_type == mj.mjtGeom.mjGEOM_SDF
    camera = mj.MjvCamera()
    camera.lookat[:] = [0, 0, 0.045]
    camera.distance, camera.elevation, camera.azimuth = 0.32, -22, 85
    option = mj.MjvOption()
    scene = mj.MjvScene(model, maxgeom=2000)
    paused = False
    target = 0.0
    cursor = glfw.get_cursor_pos(window)

    def reset():
        nonlocal target
        target = 0.0
        mj.mj_resetDataKeyframe(model, data, key.id)
        mj.mj_forward(model, data)

    def on_key(window, code, scancode, action, mods):
        nonlocal paused
        if action != glfw.PRESS:
            return
        if code == glfw.KEY_R:
            reset()
        elif code == glfw.KEY_SPACE:
            paused = not paused
        elif code == glfw.KEY_C:
            flag = mj.mjtVisFlag.mjVIS_CONTACTPOINT
            option.flags[flag] = not option.flags[flag]
        elif code == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)

    def move(window, x, y):
        nonlocal cursor
        dx, dy = x - cursor[0], y - cursor[1]
        cursor = x, y
        height = max(1, glfw.get_window_size(window)[1])
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_ROTATE_V, dx / height, dy / height, camera)

    def zoom(window, dx, dy):
        mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * dy, camera)

    glfw.set_key_callback(window, on_key)
    glfw.set_cursor_pos_callback(window, move)
    glfw.set_scroll_callback(window, zoom)
    reset()
    heights = data.xpos[parts, 2].copy()
    frames = 0
    fps = "..."
    start = time.perf_counter()
    while not glfw.window_should_close(window):
        now = time.perf_counter()
        glfw.poll_events()
        width, height = glfw.get_framebuffer_size(window)
        if width < 2 or height < 2:
            glfw.wait_events_timeout(0.1)
            continue
        if not paused:
            # Advance one 60 Hz frame at a time, retaining fractional physics steps.
            target += 1 / 60
            steps = int(target / model.opt.timestep)
            target -= steps * model.opt.timestep
            mj.mj_step(model, data, nstep=steps)
            mj.mj_forward(model, data)

        sidebar = min(320, width // 2)
        viewport = mj.MjrRect(0, 0, width - sidebar, height)
        panel = mj.MjrRect(viewport.width, 0, sidebar, height)
        mj.mjv_updateScene(model, data, option, None, camera, mj.mjtCatBit.mjCAT_ALL, scene)
        mj.mjr_render(viewport, scene, context)
        mj.mjr_rectangle(panel, 0.10, 0.12, 0.15, 1)
        bolt, steel, brass = (heights - data.xpos[parts, 2]) * 1000
        contacts = sdf[data.contact.geom].all(axis=1).sum()
        if now - start >= 0.5:
            fps = f"{frames / (now - start):.1f}"
            start, frames = now, 0
        text = (
            f"MuJoCo {mj.__version__}\n{key.name}\n\n"
            f"Time   {data.time:.2f} s {'(paused)' if paused else ''}\n"
            f"Timestep   {model.opt.timestep * 1000:g} ms\nFPS   {fps}\n\n"
            f"SDF geometries   {sdf.sum()}\nSDF contacts   {contacts}\n\n"
            f"Travel (mm)\nBolt   {bolt:.2f}\nSteel nut   {steel:.2f}\nBrass nut   {brass:.2f}\n\n"
            "R   Reload keyframe\nSpace   Pause / resume\nC   Toggle contacts"
        )
        mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT, panel, text, "", context)
        glfw.swap_buffers(window)
        frames += 1
        time.sleep(max(0, now + 1 / 60 - time.perf_counter()))


def main():
    model = mj.MjModel.from_xml_path(str(SCENE))
    if not glfw.init():
        raise RuntimeError("Could not initialize GLFW")
    window = context = None
    try:
        window = glfw.create_window(1280, 800, "MuJoCo - SDF screw", None, None)
        if not window:
            raise RuntimeError("Could not create the render window")
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150)
        run(window, model, context)
    finally:
        if context is not None:
            context.free()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()


if __name__ == "__main__":
    main()
