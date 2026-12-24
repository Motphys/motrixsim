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

"""SDF contact demo for worm gear."""

from _common import run_mechanism

if __name__ == "__main__":
    run_mechanism(
        scene="worm",
        title="蜗轮蜗杆",
        view=([0, -0.018, 0], 0.155, -49, 76),
        joints={"worm": "蜗杆", "wheel": "蜗轮"},
        actuator="worm_speed",
        label="蜗杆目标角速度",
        unit="rad/s",
        hint="正值正转，负值反转，0 停转。",
    )
