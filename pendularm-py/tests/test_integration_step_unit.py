import support
from pendularm.nodes.arm_sim_node.integration_step import handle


def test_integration_step_samples_and_rejections():
    reply = handle(support.args('{"function":"1","x0":2,"xdot0":3,"dt":0.5,"steps":4,"integrator":"euler"}'))
    assert reply.result is True and reply.status == "", reply
    assert reply.values["times"] == [0.0, 0.5, 1.0, 1.5, 2.0], reply.values
    assert reply.values["positions"] == [2.0, 3.5, 5.25, 7.25, 9.5], reply.values
    assert reply.values["velocities"] == [3.0, 3.5, 4.0, 4.5, 5.0], reply.values
    defaulted = handle(support.args('{"function":"t","x0":4,"dt":0.1,"steps":1,"integrator":"rk4"}'))
    assert defaulted.values["velocities"][0] == 0.0 and defaulted.values["positions"][0] == 4.0, defaulted
    for request in [
        '{"function":"wat(t)","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"(t","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":0,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":-0.1,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":0,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":1.5,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"bogus"}',
        '{"function":"t","x0":0,"dt":1,"steps":1}',
        '{"function":"t","x0":"0","dt":1,"steps":1,"integrator":"euler"}',
    ]:
        rejected = handle(support.args(request))
        assert rejected.result is False and rejected.status, request
    assert handle(support.args('{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"verlet"}')).result is True
