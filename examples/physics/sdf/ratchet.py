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

"""SDF contact demo for ratchet and pawl."""

from _common import run_mechanism

if __name__ == "__main__":
    run_mechanism(
        scene="ratchet",
        title="棘轮与棘爪",
        view=([0.012, 0, 0], 0.135, -62, 85),
        joints={"ratchet": "棘轮", "pawl": "棘爪"},
        actuator="torque",
        label="棘轮驱动力矩",
        unit="N·m",
        hint="正值正向驱动，负值测试止回，0 撤去力矩。",
    )
