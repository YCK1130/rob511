UNVISITED = float("inf")


def heap_push(heap, key, item):
    position = len(heap)
    heap.append(None)
    while position > 0:
        parent = (position - 1) >> 1
        above = heap[parent]
        if key <= above[0]:
            break
        heap[position] = above
        position = parent
    heap[position] = (key, item)


def heap_pop(heap):
    last = heap.pop()
    if not heap:
        return last[1]
    top = heap[0]
    end = len(heap)
    last_pair = max(end - 2, 0)
    position = 0
    child = 1
    while child <= last_pair:
        if heap[child][0] <= heap[child + 1][0]:
            child += 1
        heap[position] = heap[child]
        position = child
        child = 2 * position + 1
    if child == end - 1:
        heap[position] = heap[child]
        position = child
    key = last[0]
    while position > 0:
        parent = (position - 1) >> 1
        above = heap[parent]
        if key <= above[0]:
            break
        heap[position] = above
        position = parent
    heap[position] = last
    return top[1]


class PlanTrace:
    def __init__(self, path, explored):
        self.path = path
        self.explored = explored

    def __repr__(self):
        length = None if self.path is None else len(self.path)
        return "PlanTrace(path_length={}, explored={})".format(
            length, len(self.explored)
        )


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
    height = grid.height
    free = grid.free_flags()
    goal_x, goal_y = goal
    goal_index = goal_y * width + goal_x
    start_index = start[1] * width + start[0]
    cell_count = width * height
    key_scale = cell_count + 1
    g_score = [UNVISITED] * cell_count
    came_from = [-1] * cell_count
    closed = bytearray(cell_count)
    explored = []

    g_score[start_index] = 0
    open_set = []
    heap_push(open_set, -manhattan(start, goal) * key_scale, start_index)
    while open_set:
        current = heap_pop(open_set)
        if closed[current]:
            continue
        explored.append(current)
        if current == goal_index:
            return PlanTrace(
                reconstruct(came_from, current, width),
                [(index % width, index // width) for index in explored],
            )
        closed[current] = 1
        tentative = g_score[current] + 1
        x = current % width
        y = current // width
        for neighbor_x, neighbor_y, neighbor in (
            (x + 1, y, current + 1),
            (x - 1, y, current - 1),
            (x, y + 1, current + width),
            (x, y - 1, current - width),
        ):
            if (
                not (0 <= neighbor_x < width and 0 <= neighbor_y < height)
                or not free[neighbor]
            ):
                continue
            if tentative < g_score[neighbor]:
                g_score[neighbor] = tentative
                came_from[neighbor] = current
                estimate = (
                    tentative + abs(neighbor_x - goal_x) + abs(neighbor_y - goal_y)
                )
                heap_push(open_set, tentative - estimate * key_scale, neighbor)
    return PlanTrace(None, [(index % width, index // width) for index in explored])


def reconstruct(came_from, goal_index, width):
    path = [goal_index]
    cursor = came_from[goal_index]
    while cursor != -1:
        path.append(cursor)
        cursor = came_from[cursor]
    path.reverse()
    return [(index % width, index // width) for index in path]
