from dataclasses import dataclass
from typing import List, Optional

from robot_ik.linalg import add_to_diagonal, column_dots, column_gram, pseudo_solve
from robot_ik.rotation import angle, multiply, rotation_vector, transpose

JACOBIAN_TRANSPOSE = "JacobianTranspose"
JACOBIAN_PSEUDOINVERSE = "JacobianPseudoinverse"
METHODS = (JACOBIAN_TRANSPOSE, JACOBIAN_PSEUDOINVERSE)


@dataclass
class Target:
    position: object
    rotation: list


@dataclass
class StepSettings:
    method: str
    step_length: float
    damping: float
    position_only: bool


@dataclass
class Tolerances:
    position: float
    orientation: float
    max_iterations: int


@dataclass
class PoseError:
    position: float
    orientation: Optional[float]


@dataclass
class Solution:
    configuration: List[float]
    converged: bool
    error: PoseError
    iterations: int


def error_vector(pose, target, position_only):
    e = target.position - pose.end.translation
    if position_only:
        return [e.x, e.y, e.z]
    rotation = rotation_vector(multiply(target.rotation, transpose(pose.end.rotation.to_matrix())))
    return [e.x, e.y, e.z, rotation.x, rotation.y, rotation.z]


def pose_error(pose, target, position_only):
    position = (target.position - pose.end.translation).norm()
    orientation = None if position_only else angle(multiply(transpose(target.rotation), pose.end.rotation.to_matrix()))
    return PoseError(position, orientation)


def step(chain, q, target, settings):
    pose = chain.pose(q)
    error = error_vector(pose, target, settings.position_only)
    width = len(error)
    columns = [column[:width] for column in chain.jacobian(q)]
    if settings.method == JACOBIAN_TRANSPOSE:
        direction = column_dots(columns, error)
    else:
        system = add_to_diagonal(column_gram(columns, width), settings.damping * settings.damping)
        direction = column_dots(columns, pseudo_solve(system, error))
    return [value + settings.step_length * delta for value, delta in zip(q, direction)]


def within(error, tolerances):
    if not error.position < tolerances.position:
        return False
    return error.orientation is None or error.orientation < tolerances.orientation


def solve(chain, start, target, settings, tolerances):
    q = list(start)
    chain.clamp(q)
    iterations = 0
    while True:
        error = pose_error(chain.pose(q), target, settings.position_only)
        converged = within(error, tolerances)
        if converged or iterations >= tolerances.max_iterations:
            return Solution(q, converged, error, iterations)
        following = step(chain, q, target, settings)
        chain.clamp(following)
        iterations += 1
        if following == q:
            return Solution(q, False, error, iterations)
        q = following
