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

"""Camera paths. Each frame specifies simulation time, target, horizontal span and viewing angles."""

import numpy as np
from _mpm_studio import FPS
from scipy.interpolate import CubicSpline, PchipInterpolator

PRESS_END = 16 - 1 / FPS
# The press and initial rebound are presented in slow motion.
PRESS_TIMING = np.array(
    [
        [0, 0],
        [0.96, 0.029],
        [1.64, 0.063],
        [2.38, 0.103],
        [3.3, 0.151],
        [4.5, 0.222],
        [5.16, 0.262],
        [6.07, 0.309],
        [6.55, 0.34],
        [7.13, 0.38],
        [7.86, 0.445],
        [8.78, 0.534],
        [9.84, 0.684],
        [10.56, 0.815],
        [11.29, 1.028],
        [12.40, 1.68],
        [13.80, 2.55],
        [15.0, 3.21],
        [PRESS_END, 3.6],
    ]
)


# Camera: target xyz in m, horizontal width at the target, elevation/azimuth (deg).
PRESS_CAMERA = np.array(
    [
        [0.0, 0.000, -0.004, 0.046, 0.539, 14.8, 102.0],
        [1.57, 0.001, -0.002, 0.049, 0.531, 12.0, 98.0],
        [2.41, 0.001, 0.000, 0.055, 0.524, 10.3, 94.5],
        [4.5, 0.004, 0.000, 0.046, 0.498, 8.0, 87.5],
        [5.22, 0.004, 0.000, 0.045, 0.500, 8.7, 86.5],
        [6.16, 0.003, 0.000, 0.057, 0.531, 11.6, 86.2],
        [7.23, 0.000, 0.000, 0.067, 0.558, 14.6, 88.5],
        [8.38, -0.004, 0.000, 0.060, 0.566, 17.7, 92.4],
        [9.20, -0.003, 0.000, 0.047, 0.560, 22.5, 96.4],
        [9.91, 0.017, -0.002, 0.050, 0.525, 28.4, 98.8],
        [10.66, 0.073, -0.010, 0.061, 0.392, 38.1, 98.0],
        [11.47, 0.117, -0.017, 0.068, 0.268, 45.8, 93.0],
        [12.01, 0.131, -0.020, 0.070, 0.230, 48.1, 88.2],
        [12.39, 0.129, -0.020, 0.070, 0.235, 47.7, 85.1],
        [12.94, 0.104, -0.015, 0.064, 0.311, 44.1, 81.5],
        [13.80, 0.026, -0.005, 0.039, 0.514, 32.0, 81.8],
        [14.36, 0.002, -0.003, 0.033, 0.558, 28.4, 84.0],
        [15.23, 0.000, -0.002, 0.032, 0.550, 27.3, 86.3],
        [PRESS_END, 0.000, -0.002, 0.032, 0.548, 27.1, 87.1],
    ]
)


# Film s, simulation s, aim x/y/z, horizontal field at focus, camera height angle,
# azimuth. The camera uses a single projection at each frame time.
PENDULUM_CAMERA = np.array(
    [
        (0.0, 0.08, -0.305, 0.0, 1.386, 6.02, 11.5, 58.0),
        (0.7, 0.181, -0.306, 0.0, 1.324, 5.8, 11.0, 60.0),
        (1.3, 0.348, -0.281, 0.0, 1.189, 5.39, 10.35, 63.0),
        (1.8, 0.51, -0.135, 0.0, 0.966, 4.66, 9.4, 67.0),
        (2.4, 0.665, 0.084, 0.0, 0.797, 3.88, 8.2, 72.5),
        (3.0, 0.735, 0.24, 0.0, 0.730, 3.521, 7.1, 77.6),
        (3.85, 0.802, 0.354, 0.0, 0.698, 3.296, 7.2, 83.4),
        (4.2, 0.829, 0.38, 0.0, 0.694, 3.284, 7.7, 85.2),
        (4.72, 0.878, 0.405, 0.0, 0.714, 3.348, 8.3, 87.5),
        (5.23, 0.94, 0.444, 0.0, 0.749, 3.562, 8.75, 90.0),
        (5.95, 1.055, 0.556, 0.0, 0.769, 3.877, 10.1, 94.2),
        (6.8, 1.222, 0.718, 0.0, 0.719, 4.222, 13.2, 98.6),
        (7.68, 1.442, 0.962, -0.048, 0.665, 4.78, 17.4, 101.7),
        (8.5, 1.716, 1.277, -0.130, 0.612, 5.366, 21.82, 104.3),
        (9.4, 2.093, 1.802, -0.184, 0.602, 6.303, 25.07, 106.8),
        (10.28, 2.474, 2.261, -0.245, 0.611, 7.145, 27.25, 109.0),
        (11.0, 2.738, 2.399, -0.255, 0.633, 7.449, 28.46, 110.6),
    ]
)


def press_track() -> np.ndarray:
    time = np.arange(16 * FPS) / FPS
    view = CubicSpline(
        PRESS_CAMERA[:, 0],
        PRESS_CAMERA[:, 1:],
        bc_type=((1, np.array([0, 0, 0, -0.003, -1.2, -1.5])), (1, np.zeros(6))),
    )
    return np.column_stack((PchipInterpolator(*PRESS_TIMING.T)(time), view(time)))


def pendulum_track() -> np.ndarray:
    curve = CubicSpline(PENDULUM_CAMERA[:, 0], PENDULUM_CAMERA[:, 1:], bc_type="natural")
    return curve(np.arange(11 * FPS) / FPS)
