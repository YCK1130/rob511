import math

import support

from pendularm.arm import Arm, Parameters, acceleration, gravity_load, mass_matrix


def test_mass_matrix_gravity_and_coupling_are_consistent():
    for links in (2, 3):
        params = support.uneven_params(links)
        for q in support.poses(links):
            m = mass_matrix(params, q)
            for i in range(links):
                for j in range(links):
                    assert abs(m[i][j] - m[j][i]) < 1e-12, (links, q, m)
            assert m[0][0] > 0.0 and m[0][0] * m[1][1] - m[0][1] * m[1][0] > 0.0, m
            g = gravity_load(params, q)
            for axis in range(links):
                plus, minus = list(q), list(q)
                plus[axis] += 1e-6
                minus[axis] -= 1e-6
                gradient = (
                    support.potential_energy(params, plus)
                    - support.potential_energy(params, minus)
                ) / 2e-6
                assert abs(g[axis] - gradient) < 1e-5, (links, axis, g[axis], gradient)
    coupling = []
    for links in (2, 3):
        params = Parameters(links)
        params.gravity = 0.0
        qdot = [2.0] + [0.0] * (links - 1)
        effort = [1.0] + [0.0] * (links - 1)
        a = acceleration(params, [0.4] * links, qdot, effort, 0.0)
        assert all(abs(value) > 1e-3 for value in a[1:]), (links, a)
        coupling.append(sum(abs(value) for value in a[1:]))
    assert coupling[1] > coupling[0], coupling


def test_unpowered_arm_falls_and_conserves_energy():
    for links in (2, 3):
        arm = Arm(links)
        arm.params = support.uneven_params(links)
        start = support.total_energy(arm.params, arm.position, arm.velocity)
        lowest = 0.0
        for _ in range(3000):
            arm.advance()
            lowest = min(lowest, arm.position[0])
        assert lowest < -0.5, (links, lowest)
        assert all(effort == 0.0 for effort in arm.effort), arm.effort
        end = support.total_energy(arm.params, arm.position, arm.velocity)
        assert abs(end - start) < 5e-3, (links, start, end)


def test_pid_holds_setpoint_with_effort_equal_to_gravity_load():
    for links in (2, 3):
        arm = Arm(links)
        target = [0.6, -0.4, 0.3][:links]
        arm.set_setpoint(target)
        arm.pid.set_enabled(True)
        support.run_ticks(arm, 12.0)
        load = gravity_load(arm.params, arm.position)
        for joint in range(links):
            assert abs(arm.position[joint] - target[joint]) < 1e-3, (
                links,
                arm.position,
            )
            assert abs(arm.velocity[joint]) < 1e-3, (links, arm.velocity)
            assert abs(arm.effort[joint] - load[joint]) < 0.05, (
                links,
                arm.effort,
                load,
            )


def test_default_gains_settle_fast_and_saturation_does_not_wind_up():
    for links in (2, 3):
        arm = Arm(links)
        target = [1.7, 1.95, -0.8][:links]
        arm.set_setpoint(target)
        arm.pid.set_enabled(True)
        support.run_ticks(arm, 3.0)
        assert all(abs(arm.position[j] - target[j]) < 0.01 for j in range(links)), (
            links,
            arm.position,
        )
    arm = Arm(2)
    arm.set_effort_limit([15.0, None])
    arm.set_setpoint([1.7, 1.95])
    arm.pid.set_enabled(True)
    arm.run_for(0.2)
    assert arm.effort[0] == 15.0, arm.effort
    assert abs(arm.pid.integral[0]) < 1e-9, arm.pid.integral
    support.run_ticks(arm, 6.0)
    assert (
        abs(arm.position[0] - 1.7) < 0.01 and abs(arm.position[1] - 1.95) < 0.01
    ), arm.position


def test_integral_resets_and_simulation_clock_rules():
    arm = Arm(2)
    assert not arm.pid.enabled
    arm.pid.set_enabled(True)
    arm.set_setpoint([1.0, 1.0])
    arm.run_for(0.5)
    accumulated = list(arm.pid.integral)
    assert all(value != 0.0 for value in accumulated), accumulated
    arm.set_gains(kp=[1.0, 1.0])
    assert arm.pid.integral == accumulated, "changing gains must not touch the integral"
    arm.pid.set_enabled(True)
    assert arm.pid.integral == accumulated, "enable while enabled is not a re-enable"
    arm.pid.set_enabled(False)
    arm.pid.set_enabled(True)
    assert arm.pid.integral == [0.0, 0.0]
    arm.run_for(0.5)
    arm.reset()
    assert (arm.pid.integral, arm.position, arm.velocity, arm.setpoint, arm.time) == (
        [0.0] * 2,
        [0.0] * 2,
        [0.0] * 2,
        [0.0] * 2,
        0.0,
    )
    arm.params.gravity = 0.0
    arm.run_for(1.0)
    assert all(abs(q) < 1e-12 for q in arm.position), arm.position

    clock = Arm(2)
    clock.timestep = 0.004
    for _ in range(60):
        clock.run_for(1.0 / 60.0)
    assert abs(clock.time - 1.0) < 0.005, clock.time
    clock.paused = True
    frozen = (clock.time, list(clock.position))
    clock.pid.set_enabled(True)
    clock.run_for(1.0)
    assert (clock.time, clock.position, clock.pid.integral) == (
        frozen[0],
        frozen[1],
        [0.0, 0.0],
    )
    clock.paused = False
    clock.run_for(0.1)
    assert abs(clock.time - frozen[0] - 0.1) < 0.005, "paused time must not be replayed"
    clock.timestep = 0.05
    before = clock.time
    for _ in range(60):
        clock.run_for(1.0 / 60.0)
    assert abs(clock.time - before - 1.0) < 0.06, clock.time


def test_aggressive_gains_diverge_only_at_a_huge_timestep():
    stable, unstable = Arm(2), Arm(2)
    for arm in (stable, unstable):
        arm.set_gains([500.0] * 2, [0.0] * 2, [50.0] * 2)
        arm.pid.set_enabled(True)
        arm.set_setpoint([0.5, 0.5])
    stable.timestep = 0.001
    unstable.timestep = 0.2
    support.run_ticks(stable, 5.0)
    support.run_ticks(unstable, 5.0)
    assert all(
        math.isfinite(q) and abs(q) < 2.0 for q in stable.position
    ), stable.position
    assert any(
        not math.isfinite(q) or abs(q) > 100.0 for q in unstable.position
    ), unstable.position


if __name__ == "__main__":
    test_mass_matrix_gravity_and_coupling_are_consistent()
    test_unpowered_arm_falls_and_conserves_energy()
    test_pid_holds_setpoint_with_effort_equal_to_gravity_load()
    test_default_gains_settle_fast_and_saturation_does_not_wind_up()
    test_integral_resets_and_simulation_clock_rules()
    test_aggressive_gains_diverge_only_at_a_huge_timestep()
