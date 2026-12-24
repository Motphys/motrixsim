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

"""用四个执行器操作挂锁。锁芯、弹子、锁梁和孔壁均参与接触。"""

import math
import time

import numpy as np
from _common import ASSETS, FrameRate, ensure_render_main_thread

import motrixsim as ms

FOLDER = ASSETS / "lock"


def ramp(t, start, end):
    u = min(1, max(0, (t - start) / (end - start)))
    return u * u * (3 - 2 * u)


class Demo:
    def __init__(self):
        self.fps = FrameRate()
        self.turns = 0
        self.load_key(False)

    def load_key(self, wrong):
        self.wrong = wrong
        self.model = ms.load_model(FOLDER / ("wrong_key.xml" if wrong else "scene.xml"))
        self.pair = set(self.model.low.get_collider_indices("pin3") + self.model.low.get_collider_indices("shell"))
        self.start_turn = self.turns
        self.blocked = False
        self.hit = False
        self.max_angle = 0.0
        self.data = ms.SceneData(self.model)
        self.model.keyframes[0].apply(self.data)
        names = self.model.joint_names
        pos = dict(zip(names, self.model.joint_dof_pos_indices, strict=True))
        vel = dict(zip(names, self.model.joint_dof_vel_indices, strict=True))
        self.insert = pos["insert"]
        self.turn = pos["turn"]
        self.plug = pos["plug"]
        self.keeper = pos["keeper"]
        self.shackle = pos["shackle"]
        self.swivel = pos["swivel"]
        self.turn_vel = vel["turn"]
        self.shackle_vel = vel["shackle"]
        self.travel = self.model.actuator_names.index("travel")
        self.key_torque = self.model.actuator_names.index("key_torque")
        self.swing = self.model.actuator_names.index("swing")
        self.press = self.model.actuator_names.index("press")
        self.ctrl = np.zeros(self.model.num_actuators, dtype=ms.real_dtype())
        self.phase = "locked"
        self.request = False
        self.tick = 0
        self.status = "已上锁"
        self.steps = round(0.01 / self.model.options.timestep)
        self.model.forward_kinematic(self.data)

    def try_wrong(self):
        if self.phase == "locked":
            self.load_key(True)
            self.phase = "testing"
            self.status = "插入错钥匙"

    def unlock(self):
        if self.phase == "locked":
            if self.wrong:
                self.load_key(False)
            self.phase = "opening"
            self.status = "插入钥匙"
            self.tick = 0

    def lock(self):
        if self.phase == "opening":
            self.request = True
        elif self.phase == "open":
            self.phase = "closing"
            self.tick = 490
            self.request = False

    def stop(self, message):
        self.phase = "error"
        self.status = message

    def step(self):
        if self.phase == "open":
            self.model.step_n(self.data, self.steps)
            if self.data.dof_pos[self.plug] < 1.25 or self.data.dof_pos[self.shackle] < 0.026:
                self.stop("留钥检查失败")
            return
        if self.phase not in ("opening", "closing", "testing"):
            return
        t = self.tick * 0.01
        q = self.data.dof_pos
        height = q[self.shackle]
        base = math.tau * (self.turns - self.start_turn)
        if self.tick == 280 and q[self.insert] < 0.0408:
            return self.stop("钥匙未到位")
        if not self.wrong and self.tick == 490 and (height < 0.026 or q[self.plug] < 1.3):
            return self.stop("锁梁未完全弹起")
        if not self.wrong and 490 <= self.tick <= 840 and height < 0.024:
            return self.stop("锁梁高度不足")
        if 840 <= self.tick <= 910 and abs(q[self.swivel] - base - math.tau) > 0.002:
            return self.stop("锁梁未对准")
        if self.tick == 920 and abs(height) > 0.0002:
            return self.stop("锁梁未压到底")
        if self.tick in (1070, 1100) and (
            abs(q[self.turn]) > 0.045 or abs(q[self.plug]) > 0.05 or height > 0.001 or q[self.keeper] > 0.0002
        ):
            return self.stop("偏心销未归位")
        if self.wrong and self.tick == 510 and (not self.blocked or abs(q[self.plug]) > 0.05 or height > 0.001):
            return self.stop("试拧结果异常，停止拔出")
        withdraw = 5.1 if self.wrong else 11
        travel = 0.041 * (ramp(t, 0, 2.5) - 1 - ramp(t, withdraw, withdraw + 2.5))
        # 单向施力，只在开锁阶段拧动钥匙。此后扭簧和接触决定转角。
        target_angle = 1.57 * ramp(t, 2.8, 4.2)
        torque = 0.0
        if 280 <= self.tick < 440:
            torque = max(
                0,
                min(
                    0.04,
                    0.16 * (target_angle - q[self.turn])
                    - 0.004 * self.data.dof_vel[self.turn_vel]
                    + 0.008 * target_angle
                    + 0.0032,
                ),
            )
        swing = base if self.wrong else base + math.tau * ramp(t, 4.9, 7.9)
        press = 0.0
        if 840 < self.tick < 1070:
            target = 0.027 * (1 - ramp(t, 8.4, 9.1))
            press = min(
                0,
                max(-3, 450 * (target - height) - 8 * self.data.dof_vel[self.shackle_vel] - 0.198),
            )
        for end, label in [
            (280, "插入钥匙"),
            (490, "转动锁芯 · 弹起"),
            (790, "锁梁旋转"),
            (840, "对准锁孔"),
            (910, "按下锁梁"),
            (1100, "扭簧回正"),
            (1450, "拔出钥匙"),
        ]:
            if self.tick < end:
                self.status = label
                break
        self.ctrl[self.travel] = travel
        self.ctrl[self.key_torque] = torque
        self.ctrl[self.swing] = swing
        self.ctrl[self.press] = press
        self.data.actuator_ctrls = self.ctrl
        self.model.step_n(self.data, self.steps)
        self.tick += 1
        if self.wrong:
            self.hit = any({c.collider_index_a, c.collider_index_b} == self.pair for c in self.data.low.get_contacts())
            if 280 < self.tick <= 440:
                self.blocked |= self.hit
                self.max_angle = max(self.max_angle, float(self.data.dof_pos[self.plug]))
            if self.data.dof_pos[self.shackle] > 0.002 or abs(self.data.dof_pos[self.plug]) > 0.15:
                return self.stop("未止转，检查接触")
            if self.tick >= 800:
                if abs(self.data.dof_pos[self.insert]) > 0.0001:
                    return self.stop("钥匙未拔出")
                self.phase = "locked"
                self.status = "错钥匙已拔出 · 保持闭锁"
            elif self.tick > 510:
                self.status = "拔出错钥匙"
            elif self.tick > 440:
                self.status = "释放扭矩"
            elif self.blocked:
                self.status = "第三颗下弹子被套筒挡住"
            elif self.tick > 280:
                self.status = "尝试转动"
            else:
                self.status = "插入错钥匙"
            return
        if self.tick == 490:
            if self.data.dof_pos[self.shackle] < 0.026 or self.data.dof_pos[self.plug] < 1.3:
                return self.stop("锁梁未完全弹起")
            self.phase = "open"
            self.status = "已打开 · 留钥"
            if self.request:
                self.lock()
        elif self.tick == 1450:
            q = self.data.dof_pos
            if abs(q[self.insert]) > 0.0001 or abs(q[self.plug]) > 0.05 or abs(q[self.shackle]) > 0.001:
                return self.stop("复锁检查失败")
            self.phase = "locked"
            self.turns += 1
            self.status = "已上锁"

    def panel(self):
        ui = ms.ui

        def readout():
            q = self.data.dof_pos
            with ui.Column():
                self.fps.show(self.model)
                ui.Text(self.status)
                if self.wrong:
                    ui.Text("第三颗下弹子与套筒：" + ("接触" if self.hit else "分离"))
                    ui.Text(f"锁芯最大转角   {math.degrees(self.max_angle):.2f}°")
                else:
                    ui.Text("关锁已排队" if self.request else "正确钥匙")
                ui.Text(f"锁梁高度   {q[self.shackle] * 1000:.1f} mm")
                ui.Text(f"旋转角度   {math.degrees(q[self.swivel] - (self.turns - self.start_turn) * math.tau):.1f}°")
                ui.Text(f"锁芯角度   {math.degrees(q[self.plug]):.1f}°")
                ui.Text(f"滑块位移   {q[self.keeper] * 1000:.2f} mm")
                ui.Text(f"钥匙驱动力矩   {self.data.actuator_ctrls[self.key_torque] * 1000:.1f} mN·m")
                ui.Text(f"扭簧储能增量   {max(0, 4 * ((q[self.plug] + 0.4) ** 2 - 0.16)):.1f} mJ")
                ui.Text(f"完成次数   {self.turns}")

        with ui.View(title="挂锁") as controls:
            with ui.Column():
                with ui.Row():
                    ui.Button("开锁", on_click=self.unlock)
                    ui.Button("关锁", on_click=self.lock)
                    ui.Button("试错钥匙", on_click=self.try_wrong)
                with ui.Section("机构状态"):
                    self.frame = ui.Frame(build_fn=readout)
                ui.Text("闭锁时可试错钥匙")
                ui.Text("开锁按钮使用正确钥匙")
                ui.Text("旋转一周 · 下压 · 自动回正")
                ui.Text("左键旋转 · 右键平移 · 滚轮缩放")
        return ui.Horizontal(
            [ui.Viewport(camera=ui.CameraRef.system(), title="装配"), controls],
            shares=[0.78, 0.22],
        )


def launch():
    demo = Demo()
    with ms.render.RenderApp(blueprint=demo.panel()) as app:
        app.launch(demo.model)
        app.system_camera.set_view([0, 0.003, 0.038], 0.224, -15, 70)
        current = demo.model
        try:
            while not app.is_closed:
                if current is not demo.model:
                    pose = app.system_camera.pose.copy()
                    app.launch(demo.model)
                    app.system_camera.set_pose(pose[:3], pose[3:])
                    current = demo.model
                start = time.monotonic()
                demo.step()
                demo.step()
                demo.fps.tick()
                app.rebuild(demo.frame)
                app.sync(demo.data)
                time.sleep(max(0, 0.02 - time.monotonic() + start))
        except ms.render.RenderClosedError:
            return


if __name__ == "__main__":
    ensure_render_main_thread()
    launch()
