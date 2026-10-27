NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))
UNVISITED = float("inf")


class MaxHeap:
    def __init__(self):
        self.data = []

    def __len__(self):
        return len(self.data)

    def push(self, key, item):
        self.data.append((key, item))
        self._sift_up(0, len(self.data) - 1)

    def pop(self):
        last = self.data.pop()
        if not self.data:
            return last[1]
        top = self.data[0]
        self.data[0] = last
        self._sift_down_to_bottom(0)
        return top[1]

    def _sift_up(self, start, position):
        data = self.data
        element = data[position]
        while position > start:
            parent = (position - 1) // 2
            if element[0] <= data[parent][0]:
                break
            data[position] = data[parent]
            position = parent
        data[position] = element

    def _sift_down_to_bottom(self, position):
        data = self.data
        end = len(data)
        start = position
        element = data[position]
        child = 2 * position + 1
        while child <= max(end - 2, 0):
            if data[child][0] <= data[child + 1][0]:
                child += 1
            data[position] = data[child]
            position = child
            child = 2 * position + 1
        if child == end - 1:
            data[position] = data[child]
            position = child
        data[position] = element
        self._sift_up(start, position)


class PlanTrace:
    def __init__(self, path, explored):
        self.path = path
        self.explored = explored

    def __repr__(self):
        length = None if self.path is None else len(self.path)
        return "PlanTrace(path_length={}, explored={})".format(length, len(self.explored))


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def plan(grid, start, goal):
    return plan_with_exploration(grid, start, goal).path


def plan_with_exploration(grid, start, goal):
    if not grid.is_free(*start) or not grid.is_free(*goal):
        return PlanTrace(None, [])
    if start == goal:
        return PlanTrace([start], [start])
    if grid.all_free():
        return PlanTrace(straight_path(start, goal), [])
    return search(grid, start, goal)


def straight_path(start, goal):
    path = [start]
    x, y = start
    while x != goal[0]:
        x += 1 if goal[0] > x else -1
        path.append((x, y))
    while y != goal[1]:
        y += 1 if goal[1] > y else -1
        path.append((x, y))
    return path


def search(grid, start, goal):
    width = grid.width

    def index(cell):
        return cell[1] * width + cell[0]

    cell_count = grid.width * grid.height
    g_score = [UNVISITED] * cell_count
    came_from = [None] * cell_count
    closed = [False] * cell_count
    explored = []

    g_score[index(start)] = 0
    open_set = MaxHeap()
    open_set.push((-manhattan(start, goal), 0), start)
    while open_set:
        current = open_set.pop()
        current_index = index(current)
        if closed[current_index]:
            continue
        explored.append(current)
        if current == goal:
            return PlanTrace(reconstruct(came_from, index, current), explored)
        closed[current_index] = True
        tentative = g_score[current_index] + 1
        for dx, dy in NEIGHBORS:
            neighbor = (current[0] + dx, current[1] + dy)
            if not grid.is_free(*neighbor):
                continue
            neighbor_index = index(neighbor)
            if tentative < g_score[neighbor_index]:
                g_score[neighbor_index] = tentative
                came_from[neighbor_index] = current
                open_set.push((-(tentative + manhattan(neighbor, goal)), tentative), neighbor)
    return PlanTrace(None, explored)


def reconstruct(came_from, index, goal):
    path = [goal]
    cursor = came_from[index(goal)]
    while cursor is not None:
        path.append(cursor)
        cursor = came_from[index(cursor)]
    path.reverse()
    return path
