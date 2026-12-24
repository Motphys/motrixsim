"""Validate the CPU randomization example without creating a renderer."""

import sys
from pathlib import Path

import numpy as np
import pytest

import motrixsim as mx

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
from randomize import actuator_force_range, contact_parameters  # noqa: E402


@pytest.mark.parametrize("parameter", ["response", "impedance", "force"])
def test_comparison_and_reset(parameter):
    result = (
        actuator_force_range.run(headless=True)
        if parameter == "force"
        else contact_parameters.run(parameter, headless=True)
    )
    assert result.shape == (4,)
    assert np.isfinite(result).all()
    if parameter == "response":
        assert np.all(np.diff(result) < -0.001)
    elif parameter == "impedance":
        assert np.all(np.diff(result) > 0.001)
    else:
        assert result[0] + 0.05 < result[1] < result[2]
        np.testing.assert_allclose(result[2], result[3], atol=0.01)


@pytest.mark.parametrize(
    "parameter,setter_name,valid,invalid",
    [
        ("response", "set_contact_response_override", [0.05, 1.0], [0.0, 1.0]),
        ("impedance", "set_contact_impedance_override", [0.4, 0.8, 0.01, 0.5, 2], [0.4, 0.8, 0, 0.5, 2]),
        ("force", "set_force_range_override", [-2, 3], [3, -2]),
    ],
)
def test_broadcast_selection_and_invalid_rows(parameter, setter_name, valid, invalid):
    prepared = actuator_force_range.prepare() if parameter == "force" else contact_parameters.prepare(parameter)
    model, data, _ = prepared
    target = model.get_actuator("servo") if parameter == "force" else model.get_geom("box_geom")
    setter = getattr(target, setter_name)
    getter = getattr(target, setter_name.replace("set_", "get_"))
    default = getattr(target, setter_name.removeprefix("set_").removesuffix("_override"))
    defaults = np.tile(default if default is not None else [-np.inf, np.inf], (4, 1))
    setter(data, valid)
    expected = np.tile(np.asarray(valid, dtype=np.float32), (4, 1))
    np.testing.assert_allclose(getter(data), expected)
    setter(data[mx.DisjointIndices([3, 1])], np.array([invalid, valid], dtype=np.float32))
    np.testing.assert_allclose(getter(data), expected)
    with pytest.raises(ValueError):
        setter(data, np.tile(valid, (3, 1)).astype(np.float32))
    np.testing.assert_allclose(getter(data), expected)
    data[mx.DisjointIndices([1])].reset(model)
    expected[1] = defaults[1]
    np.testing.assert_allclose(getter(data), expected)


def test_contact_measurement_starts_at_authored_height_after_reset():
    model, data, _ = contact_parameters.prepare("response")
    box = model.get_link("box")
    model.forward_kinematic(data)

    def observe():
        return box.get_position(data)[:, 2]

    np.testing.assert_allclose(observe(), 0.25)
    for _ in range(100):
        model.step(data, post_kinematics=True)
    data.reset(model, reset_overrides=False)
    model.forward_kinematic(data)
    np.testing.assert_allclose(observe(), 0.25)


def test_explicit_pair_uses_its_own_contact_parameters():
    pair = '<contact><pair geom1="floor" geom2="box_geom" solref="0.02 1"/></contact>'
    source = contact_parameters.MODEL_PATH
    xml = source.read_text().replace("</motrix>", pair + "</motrix>")
    model = mx.msd.from_str(xml, "mjcf", file_path=str(source)).build()
    default = mx.SceneData(model)
    overridden = mx.SceneData(model)
    geom = model.get_geom("box_geom")
    geom.set_contact_response_override(overridden, [0.16, 1.0])
    geom.set_contact_impedance_override(overridden, [0.2, 0.2, 0.01, 0.5, 2])
    for _ in range(200):
        model.step(default)
        model.step(overridden)
    np.testing.assert_allclose(overridden.dof_pos, default.dof_pos, atol=1e-6)
    np.testing.assert_allclose(overridden.dof_vel, default.dof_vel, atol=1e-6)
