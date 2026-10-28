from pendularm import ik
from pendularm.lib import wire
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err, number, ok, optional_number, parse_numbers

SOLVE = "/ik/solve"


def handle(lengths, args):
    try:
        x = number(args, "x")
        y = number(args, "y")
        phi = optional_number(args, "phi")
        return ok({"positions": ik.solve(lengths, x, y, phi)})
    except Rejected as error:
        return err(error)


def solve_request(x, y, phi=None):
    request = {"x": x, "y": y}
    if phi is not None:
        request["phi"] = phi
    return request


def parse_solution(values):
    return parse_numbers(wire.field(values, "positions"))
