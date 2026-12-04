from motion_planning.lib import wire
from motion_planning.lib.services import err, ok, rejected

SET_PARAM = "/param_server/set_param"
GET_PARAM = "/param_server/get_param"
GET_PARAM_VERSION = "/param_server/get_param_version"


def value_and_version(value, version):
    return {"value": value, "version": version}


def never_set(status):
    return rejected(status, value_and_version(None, 0))


class ParamStore:
    def __init__(self):
        self.entries = {}

    def __repr__(self):
        return "ParamStore({})".format({name: version for name, (_, version) in self.entries.items()})

    def handle(self, service, args):
        if service == SET_PARAM:
            return self.set(args)
        if service == GET_PARAM:
            return self.get(args)
        if service == GET_PARAM_VERSION:
            return self.version(args)
        return None

    def set(self, args):
        name = wire.text(wire.field(args, "name"))
        if name is None:
            return err("'name' must be a string")
        _, version = self.entries.get(name, (None, 0))
        self.entries[name] = (wire.field(args, "value"), version + 1)
        return ok({"version": version + 1})

    def get(self, args):
        name = wire.text(wire.field(args, "name"))
        if name is None:
            return never_set("'name' must be a string")
        if name not in self.entries:
            return never_set("parameter '{}' has never been set".format(name))
        value, version = self.entries[name]
        return ok(value_and_version(value, version))

    def version(self, args):
        name = wire.text(wire.field(args, "name"))
        if name is None:
            return err("'name' must be a string")
        _, version = self.entries.get(name, (None, 0))
        return ok({"version": version})


def get_request(name):
    return {"name": name}


def parse_version(values):
    version = wire.number(wire.field(values, "version"))
    return None if version is None else int(version)
