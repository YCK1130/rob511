import time

from pendularm.ik_trial import IkTrial
from pendularm.lib.client import CLOSED, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, Publish, inbound
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err, ok
from pendularm.nodes.arm_sim_node.node import fetch_link_lengths
from pendularm.nodes.ik_action_node import node as ik_action_node
from pendularm.nodes.ik_action_node.services import FEEDBACK, RESULT, parse_feedback, parse_result
from pendularm.nodes.ik_trial_node import services
from pendularm.rng import Rng

STATUS_HZ = 20.0


def run(server_address):
    client = NodeClient(server_address, "ik_trial", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_topic(services.STATUS, "pendularm/IkTrialStatus")
        client.subscribe(FEEDBACK, "pendularm/IkActionFeedback")
        client.subscribe(RESULT, "pendularm/IkActionResult")
        for service in (services.START, services.SKIP, services.STOP):
            client.advertise_service(service, "pendularm/IkTrialControl")
        TrialNode(client, Rng.from_entropy()).serve()
    finally:
        client.close()


class TrialNode:
    def __init__(self, client, rng):
        self.client = client
        self.trial = IkTrial()
        self.rng = rng
        self.clock_start = time.monotonic()

    def now(self):
        return time.monotonic() - self.clock_start

    def serve(self):
        period = 1.0 / STATUS_HZ
        next_status = time.monotonic()
        while True:
            message = self.client.receive(next_status - time.monotonic())
            if message is CLOSED:
                return
            if message is not None:
                self.handle(message)
            if time.monotonic() >= next_status:
                self.publish_status()
                next_status = time.monotonic() + period

    def handle(self, message):
        event = inbound(message)
        if isinstance(event, Call):
            actions = {services.START: self.start, services.SKIP: self.skip, services.STOP: self.stop}
            action = actions.get(event.service)
            if action is None:
                return
            try:
                action(event.args)
                outcome = ok({})
            except Rejected as error:
                outcome = err(error)
            self.client.respond(event.service, event.call_id, outcome)
        elif isinstance(event, Publish) and event.topic == FEEDBACK:
            feedback = parse_feedback(event.msg)
            if feedback is not None:
                self.trial.on_feedback(*feedback)
        elif isinstance(event, Publish) and event.topic == RESULT:
            result = parse_result(event.msg)
            if result is not None and self.trial.on_result(*result):
                try:
                    self.submit_next()
                except Rejected:
                    pass

    def start(self, args):
        request = services.parse_start(args)
        self.trial.start(self.now(), request.duration, request.epsilon, request.success_hold)
        self.submit_next()

    def skip(self, args):
        self.trial.skip()
        self.submit_next()

    def stop(self, args):
        goal_id = self.trial.stop()
        if goal_id is not None:
            self.cancel(goal_id)

    def submit_next(self):
        try:
            lengths = fetch_link_lengths(self.client)
            goal = self.trial.next_goal(lengths, self.rng)
            goal_id = ik_action_node.send_goal(self.client, goal.target, goal.epsilon, goal.success_hold)
        except Rejected as error:
            self.trial.goal_rejected()
            raise Rejected("could not submit a target: {}".format(error)) from None
        self.trial.goal_accepted(goal_id)

    def cancel(self, goal_id):
        try:
            ik_action_node.cancel_goal(self.client, goal_id)
        except Rejected:
            pass

    def publish_status(self):
        goal_id = self.trial.tick(self.now())
        if goal_id is not None:
            self.cancel(goal_id)
        self.client.publish(services.STATUS, services.status_message(self.trial))
