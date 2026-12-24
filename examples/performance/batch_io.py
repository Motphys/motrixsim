"""Reusable CPU query/write programs and a read-only microbenchmark.

Run from the repository root: uv run python examples/performance/batch_io.py
"""

import argparse
import statistics
import time

import numpy as np

import motrixsim as mx

# tag::model[]
XML = """
<mujoco>
  <option gravity="0 0 0"/>
  <worldbody>
    <body name="arm">
      <joint name="hinge" type="hinge" axis="0 0 1"/>
      <geom type="capsule" size="0.05" fromto="0 0 0 1 0 0" mass="1"/>
    </body>
  </worldbody>
  <actuator><motor name="motor" joint="hinge"/></actuator>
</mujoco>
"""
# end::model[]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worlds", type=int, default=2048)
    parser.add_argument("--iterations", type=int, default=1000)
    args = parser.parse_args()
    if args.worlds < 2 or args.iterations < 1:
        parser.error("--worlds must be >= 2; --iterations must be >= 1")

    worlds = args.worlds
    # tag::setup[]
    model = mx.load_mjcf_str(XML)
    data = mx.SceneData(model, batch=(worlds,))

    read_plan = model.compile_query(
        {
            "q": mx.query.JointPosition(["hinge"]),
            "v": mx.query.JointVelocity(["hinge"]),
            "u": mx.query.ActuatorControls(["motor"]),
        }
    )
    reader = read_plan.allocate(data)
    write_plan = model.compile_write(
        {
            "q": mx.write.BodyJointPosition(["hinge"]),
            "u": mx.write.ActuatorCtrls(["motor"]),
        },
        forward_kinematic=True,
    )
    writer = write_plan.allocate(data)
    # end::setup[]

    # tag::execute[]
    writer["q"][:] = 0.25
    writer["u"][:] = 0.5
    writer.execute(data)
    reader.execute(data)
    np.testing.assert_allclose(reader["q"], 0.25)
    np.testing.assert_allclose(reader["u"], 0.5)
    print(f"worlds={worlds}; read buffer={reader.buffer.shape}; write buffer={writer.buffer.shape}")
    print("all worlds: q=0.25, u=0.50 [PASS]")
    # end::execute[]

    # tag::loop[]
    q = reader["q"]  # Reusable views into program-owned storage.
    v = reader["v"]
    control_writer = model.compile_write(
        {
            "u": mx.write.ActuatorCtrls(["motor"]),
        }
    ).allocate(data)
    control_u = control_writer["u"]
    for _ in range(10):
        reader.execute(data)
        control_u[:] = -q - 0.1 * v
        control_writer.execute(data)
        mx.step(model, data)
    assert np.isfinite(data.dof_pos).all()
    print("10-step control loop: finite state [PASS]")
    # end::loop[]

    # tag::selection[]
    writer["q"][:] = 0.25
    writer["u"][:] = 0.5
    writer.execute(data)
    env_ids = np.array([0, worlds - 1], dtype=np.int64)
    writer["q"][env_ids] = 0.75
    writer.execute(data, env_ids=env_ids)
    reader.execute(data)  # Read every world to verify the unselected rows too.
    expected = np.full((worlds, 1), 0.25, dtype=np.float32)
    expected[env_ids] = 0.75
    np.testing.assert_allclose(reader["q"], expected)
    np.testing.assert_allclose(reader["u"], 0.5)
    print("selected worlds: q=0.75; other worlds: q=0.25 [PASS]")
    # end::selection[]

    # tag::benchmark[]
    joint = model.get_joint("hinge")
    actuator = model.get_actuator("motor")
    link = model.get_link("arm")
    sources = [
        ("q", mx.query.JointPosition(["hinge"]), lambda: joint.get_dof_pos(data)),
        ("v", mx.query.JointVelocity(["hinge"]), lambda: joint.get_dof_vel(data)),
        ("u", mx.query.ActuatorControls(["motor"]), lambda: actuator.get_ctrl(data)),
        ("pos", mx.query.LinkPosition(["arm"]), lambda: link.get_position(data)),
        ("rot", mx.query.LinkRotation(["arm"]), lambda: link.get_rotation(data)),
        ("linear", mx.query.LinkLinearVelocity(["arm"]), lambda: link.get_linear_velocity(data)),
        ("angular", mx.query.LinkAngularVelocity(["arm"]), lambda: link.get_angular_velocity(data)),
    ]

    def measure(operation):
        start = time.perf_counter()
        for _ in range(args.iterations):
            operation()
        return (time.perf_counter() - start) * 1e6 / args.iterations

    print(f"read benchmark: {args.iterations} iterations x 7 rounds, median")
    for count in (2, 3, 5, 7):
        selected = sources[:count]
        program = model.compile_query({name: source for name, source, _ in selected}).allocate(data)
        baseline = np.empty_like(program.buffer)
        getters = [
            (baseline[:, field.offset : field.offset + field.size], getter)
            for field, (_, _, getter) in zip(program.fields, selected)
        ]

        def component_read():
            for view, getter in getters:
                view[:] = getter().reshape(worlds, -1)

        def program_read():
            program.execute(data)

        component_read()
        program_read()
        np.testing.assert_allclose(baseline, program.buffer, atol=1e-6)
        for _ in range(30):
            component_read()
            program_read()
        samples = {"component": [], "program": []}
        for round_id in range(7):
            operations = [("component", component_read), ("program", program_read)]
            for name, operation in operations[:: 1 if round_id % 2 == 0 else -1]:
                samples[name].append(measure(operation))
        direct_us = statistics.median(samples["component"])
        program_us = statistics.median(samples["program"])
        print(f"fields={','.join(name for name, _, _ in selected)}; width={program.buffer.shape[-1]}")
        print(f"  component getters + packing: {direct_us:.2f} us/call")
        print(f"  reused query program:        {program_us:.2f} us/call")
        print(f"  component/program ratio:    {direct_us / program_us:.2f}x")
    print("benchmark excludes compile, allocation, physics stepping and writes")
    # end::benchmark[]


if __name__ == "__main__":
    main()
