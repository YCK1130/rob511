import os
import re
from pathlib import Path

from urdf_fk.fsm import Fsm, FsmDocument
from urdf_fk.lib import wire
from urdf_fk.lib.errors import Rejected
from urdf_fk.lib.services import err, ok
from urdf_fk.msgs import joint_trajectory_message, parse_joint_state

JOINT_STATES = "/joint_states"
JOINT_TRAJECTORY = "/joint_trajectory"
FSM_STATUS = "/fsm/status"
UPDATE_LOGIC = "/fsm/update_logic"
GET_LOGIC = "/fsm/get_logic"
SET_RUNNING = "/fsm/set_running"
FIRE_TRANSITION = "/fsm/fire_transition"
SAVE_TO_FILE = "/fsm/save_to_file"
LOAD_FROM_FILE = "/fsm/load_from_file"
LIST_SAVED = "/fsm/list_saved"

FSM_SERVICES = (
    (UPDATE_LOGIC, "fsm/UpdateLogic"),
    (GET_LOGIC, "fsm/GetLogic"),
    (SET_RUNNING, "std_srvs/SetBool"),
    (FIRE_TRANSITION, "fsm/FireTransition"),
    (SAVE_TO_FILE, "fsm/SaveToFile"),
    (LOAD_FROM_FILE, "fsm/LoadFromFile"),
    (LIST_SAVED, "fsm/ListSaved"),
)

IDENTIFIER = re.compile(r"[A-Za-z0-9_-]{1,64}")


def valid_identifier(identifier):
    return isinstance(identifier, str) and IDENTIFIER.fullmatch(identifier) is not None


def identifier_of(args):
    identifier = wire.field(args, "identifier")
    if not valid_identifier(identifier):
        raise Rejected("'identifier' must match [A-Za-z0-9_-]{1,64}")
    return identifier


def document_fields(args):
    return {"initial_state": wire.field(args, "initial_state"), "states": wire.field(args, "states")}


class FsmNode:
    def __init__(self, directory):
        self.machine = None
        self.running = False
        self.directory = Path(directory)
        self.handlers = {
            UPDATE_LOGIC: self.update_logic,
            GET_LOGIC: self.get_logic,
            SET_RUNNING: self.set_running,
            FIRE_TRANSITION: self.fire_transition,
            SAVE_TO_FILE: self.save_to_file,
            LOAD_FROM_FILE: self.load_from_file,
            LIST_SAVED: self.list_saved,
        }

    def __repr__(self):
        return "FsmNode(machine={!r}, running={}, directory={})".format(self.machine, self.running, self.directory)

    def handle(self, service, args, now):
        handler = self.handlers.get(service)
        if handler is None:
            return None
        try:
            return handler(args, now)
        except Rejected as error:
            return err(error)

    def on_joint_states(self, message, now):
        if not self.running or self.machine is None:
            return None
        state = parse_joint_state(message)
        if state is None:
            return None
        targets = self.machine.on_joint_states(dict(state.positions), now)
        return None if targets is None else joint_trajectory_message(targets)

    def status(self, now):
        machine = self.machine
        return {
            "current_state": None if machine is None else machine.current_state().name,
            "time_in_state": 0.0 if machine is None else machine.time_in_state(now),
            "last_transition": None if machine is None else machine.last_transition,
            "running": self.running,
        }

    def with_current_target(self, outcome):
        if self.machine is not None:
            outcome.publishing(JOINT_TRAJECTORY, joint_trajectory_message(self.machine.current_target()))
        return outcome

    def update_logic(self, args, now):
        self.machine = Fsm(FsmDocument.from_message(args), now)
        self.running = True
        return self.with_current_target(ok({"current_state": self.machine.current_state().name}))

    def get_logic(self, args, now):
        if self.machine is None:
            raise Rejected("no FSM has been deployed")
        return ok(self.machine.document.to_message())

    def set_running(self, args, now):
        resumed = False
        if isinstance(args, dict) and "data" in args:
            if not isinstance(args["data"], bool):
                raise Rejected("'data' must be a boolean")
            resumed = args["data"] and not self.running
            self.running = args["data"]
        outcome = ok({"running": self.running})
        return self.with_current_target(outcome) if resumed else outcome

    def fire_transition(self, args, now):
        if not self.running:
            raise Rejected("the FSM is stopped")
        transition = wire.text(wire.field(args, "transition"))
        if transition is None:
            raise Rejected("'transition' must be a string")
        if self.machine is None:
            raise Rejected("no FSM has been deployed")
        targets = self.machine.fire(transition, now)
        return ok({"current_state": self.machine.current_state().name}).publishing(
            JOINT_TRAJECTORY, joint_trajectory_message(targets))

    def path_for(self, identifier):
        return self.directory / "{}.json".format(identifier)

    def save_to_file(self, args, now):
        path = self.path_for(identifier_of(args))
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            path.write_text(wire.encode(document_fields(args)) + "\n", encoding="utf-8")
        except OSError as error:
            raise Rejected("could not write {}: {}".format(path, error)) from None
        return ok({"path": str(path)})

    def load_from_file(self, args, now):
        identifier = identifier_of(args)
        path = self.path_for(identifier)
        try:
            text = path.read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            raise Rejected("no saved FSM '{}'".format(identifier)) from None
        try:
            document = wire.decode(text.strip())
        except wire.WireError:
            raise Rejected("{} is not valid JSON".format(path)) from None
        return ok(document_fields(document))

    def list_saved(self, args, now):
        try:
            names = os.listdir(self.directory)
        except OSError:
            names = []
        identifiers = sorted(name[:-5] for name in names if name.endswith(".json") and valid_identifier(name[:-5]))
        return ok({"identifiers": identifiers})
