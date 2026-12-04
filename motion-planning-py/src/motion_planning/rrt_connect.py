import math
import time
from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class Budget:
    max_iterations: int
    step_size: float
    deadline: float


@dataclass
class Vertex:
    state: list
    parent: Optional[int]
    added: int


@dataclass
class Tree:
    vertices: List[Vertex] = field(default_factory=list)

    @classmethod
    def rooted(cls, state):
        return cls([Vertex(list(state), None, 0)])

    def nearest(self, space, target):
        best, best_distance = 0, math.inf
        for index, vertex in enumerate(self.vertices):
            distance = space.distance(vertex.state, target)
            if distance < best_distance:
                best, best_distance = index, distance
        return best

    def path_from_root(self, index):
        path = [self.vertices[index].state]
        while self.vertices[index].parent is not None:
            index = self.vertices[index].parent
            path.append(self.vertices[index].state)
        path.reverse()
        return path


@dataclass
class Found:
    path: list


@dataclass
class NoPath:
    reason: str


@dataclass
class Search:
    start_tree: Tree
    goal_tree: Tree
    iterations: int
    outcome: object


REACHED, ADVANCED, TRAPPED = "reached", "advanced", "trapped"


def norm(values):
    total = 0.0
    for value in values:
        total += value * value
    return math.sqrt(total)


class Growth:
    def __init__(self, space, step_size):
        self.space = space
        self.step_size = step_size
        self.added = 0

    def extend(self, tree, target):
        near = tree.nearest(self.space, target)
        origin = tree.vertices[near].state
        delta = self.space.difference(origin, target)
        length = norm(delta)
        reaches = length <= self.step_size
        if reaches:
            state = list(target)
        else:
            state = [value + change * self.step_size / length for value, change in zip(origin, delta)]
        if not self.space.motion_valid(origin, state):
            return TRAPPED, None
        self.added += 1
        tree.vertices.append(Vertex(state, near, self.added))
        return (REACHED if reaches else ADVANCED), len(tree.vertices) - 1

    def connect(self, tree, target):
        while True:
            status, index = self.extend(tree, target)
            if status == REACHED:
                return index
            if status == TRAPPED:
                return None


def rrt_connect(space, start, goal, budget, rng):
    search = Search(Tree.rooted(start), Tree.rooted(goal), 0,
                    NoPath("no path found within {} iterations".format(budget.max_iterations)))
    if space.motion_valid(start, goal):
        search.outcome = Found([list(start), list(goal)])
        return search
    growth = Growth(space, budget.step_size)
    start_is_a = True
    while search.iterations < budget.max_iterations:
        if time.monotonic() >= budget.deadline:
            search.outcome = NoPath("no path found before the time limit ({} iterations)".format(search.iterations))
            break
        search.iterations += 1
        sample = space.sample(rng)
        tree_a, tree_b = (search.start_tree, search.goal_tree) if start_is_a else (search.goal_tree, search.start_tree)
        status, index_a = growth.extend(tree_a, sample)
        if status != TRAPPED:
            index_b = growth.connect(tree_b, tree_a.vertices[index_a].state)
            if index_b is not None:
                start_index, goal_index = (index_a, index_b) if start_is_a else (index_b, index_a)
                search.outcome = Found(joined_path(search.start_tree, start_index, search.goal_tree, goal_index))
                return search
        start_is_a = not start_is_a
    return search


def joined_path(start_tree, start_index, goal_tree, goal_index):
    back_half = goal_tree.path_from_root(goal_index)
    back_half.reverse()
    return start_tree.path_from_root(start_index) + back_half[1:]
