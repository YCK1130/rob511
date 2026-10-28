import math
from dataclasses import dataclass, field
from typing import List, Optional

from urdf_fk.lib import wire
from urdf_fk.lib.errors import Rejected


def string_field(value, name):
    text = wire.text(wire.field(value, name))
    if text is None:
        raise Rejected("'{}' must be a string".format(name))
    return text


def array_field(value, name):
    items = wire.array(wire.field(value, name))
    if items is None:
        raise Rejected("'{}' must be an array".format(name))
    return items


@dataclass
class Target:
    joint_names: List[str]
    positions: List[float]

    @classmethod
    def from_message(cls, value):
        names = array_field(value, "joint_names")
        if not all(isinstance(name, str) for name in names):
            raise Rejected("'joint_names' must hold strings")
        positions = [wire.number(q) for q in array_field(value, "positions")]
        if any(q is None or not math.isfinite(q) for q in positions):
            raise Rejected("'positions' must hold finite numbers")
        if len(names) != len(positions):
            raise Rejected("'joint_names' and 'positions' differ in length")
        return cls(list(names), positions)

    def to_message(self):
        return {"joint_names": list(self.joint_names), "positions": list(self.positions)}

    def pairs(self):
        return list(zip(self.joint_names, self.positions))

    def reached(self, positions, epsilon):
        return all(name in positions and abs(positions[name] - target) <= epsilon for name, target in self.pairs())


@dataclass
class Transition:
    name: str
    next_state: str


@dataclass
class State:
    name: str
    target: Target
    epsilon: float
    on_arrival: Optional[str] = None
    transitions: List[Transition] = field(default_factory=list)

    @classmethod
    def from_message(cls, value):
        name = string_field(value, "name")
        target_message = wire.field(value, "target")
        if target_message is None:
            raise Rejected("state '{}' has no target".format(name))
        target = Target.from_message(target_message)
        epsilon = wire.number(wire.field(value, "epsilon"))
        if epsilon is None:
            raise Rejected("state '{}' has no numeric epsilon".format(name))
        on_arrival = None
        if wire.field(value, "on_arrival") is not None:
            on_arrival = string_field(value, "on_arrival")
        transitions = []
        if isinstance(value, dict) and "transitions" in value:
            transitions = [
                Transition(string_field(item, "name"), string_field(item, "next_state"))
                for item in array_field(value, "transitions")
            ]
        return cls(name, target, epsilon, on_arrival, transitions)

    def to_message(self):
        message = {"name": self.name, "target": self.target.to_message(), "epsilon": self.epsilon}
        if self.on_arrival is not None:
            message["on_arrival"] = self.on_arrival
        message["transitions"] = [{"name": item.name, "next_state": item.next_state} for item in self.transitions]
        return message

    def transition(self, name):
        for item in self.transitions:
            if item.name == name:
                return item
        return None


@dataclass
class FsmDocument:
    initial_state: str
    states: List[State]

    @classmethod
    def from_message(cls, value):
        document = cls(
            string_field(value, "initial_state"),
            [State.from_message(item) for item in array_field(value, "states")],
        )
        document.validate()
        return document

    def to_message(self):
        return {"initial_state": self.initial_state, "states": [state.to_message() for state in self.states]}

    def validate(self):
        if not self.states:
            raise Rejected("an FSM needs at least one state")
        names = set()
        for state in self.states:
            if state.name in names:
                raise Rejected("state '{}' is defined twice".format(state.name))
            names.add(state.name)
        for state in self.states:
            if not state.epsilon >= 0.0:
                raise Rejected("state '{}' has a negative epsilon".format(state.name))
            transitions = set()
            for item in state.transitions:
                if item.name in transitions:
                    raise Rejected("state '{}' defines transition '{}' twice".format(state.name, item.name))
                transitions.add(item.name)
                if item.next_state not in names:
                    raise Rejected("transition '{}' leads to unknown state '{}'".format(item.name, item.next_state))
            if state.on_arrival is not None and state.on_arrival not in transitions:
                raise Rejected("state '{}' has no transition '{}' for on_arrival".format(state.name, state.on_arrival))
        if self.initial_state not in names:
            raise Rejected("initial_state '{}' is not a state".format(self.initial_state))

    def index_of(self, name):
        return [state.name for state in self.states].index(name)


class Fsm:
    def __init__(self, document, now):
        self.document = document
        self.current = document.index_of(document.initial_state)
        self.entered_at = now
        self.last_transition = None

    def __repr__(self):
        return "Fsm(current={!r}, entered_at={}, last_transition={!r})".format(
            self.current_state().name, self.entered_at, self.last_transition)

    def current_state(self):
        return self.document.states[self.current]

    def current_target(self):
        return self.current_state().target.pairs()

    def time_in_state(self, now):
        return max(now - self.entered_at, 0.0)

    def fire(self, transition, now):
        state = self.current_state()
        chosen = state.transition(transition)
        if chosen is None:
            raise Rejected("state '{}' has no transition '{}'".format(state.name, transition))
        self.current = self.document.index_of(chosen.next_state)
        self.entered_at = now
        self.last_transition = transition
        return self.current_target()

    def on_joint_states(self, positions, now):
        state = self.current_state()
        if state.on_arrival is None or not state.target.reached(positions, state.epsilon):
            return None
        try:
            return self.fire(state.on_arrival, now)
        except Rejected:
            return None
