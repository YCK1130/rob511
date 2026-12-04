import math
import time
import xml.etree.ElementTree as ElementTree

from rosbridge_client import Rosbridge

SET_PARAM = "/param_server/set_param"
GET_PARAM = "/param_server/get_param"
PLAN_2D = "/plan_path_2d"
PLAN_MOTION = "/plan_motion"
CHECK = "/check_state_validity"
PICKUP_TIMEOUT = 3.0
DENSITY = 0.05
BASE_NAMES = ("base/x", "base/y", "base/yaw")


def link(name, size=None, xyz="0 0 0", rpy="0 0 0", tag="visual"):
    if size is None:
        return '<link name="{}"/>'.format(name)
    return '<link name="{}"><{tag}><origin xyz="{}" rpy="{}"/><geometry><box size="{}"/></geometry></{tag}></link>'.format(
        name, xyz, rpy, size, tag=tag)


def joint(name, kind, parent, child, xyz="0 0 0", axis="0 0 1", limits=(-3.0, 3.0)):
    limit = '<limit lower="{}" upper="{}"/>'.format(*limits) if kind in ("revolute", "prismatic") else ""
    return '<joint name="{}" type="{}"><parent link="{}"/><child link="{}"/><origin xyz="{}"/><axis xyz="{}"/>{}</joint>'.format(
        name, kind, parent, child, xyz, axis, limit)


def planar_arm(upper=1.0, fore=0.8, limits=(-3.0, 3.0)):
    return "".join([
        '<robot name="planar">',
        link("base_link", "0.2 0.2 0.1"),
        link("upper", "{} 0.1 0.1".format(upper), xyz="{} 0 0".format(upper / 2)),
        link("fore", "{} 0.1 0.1".format(fore), xyz="{} 0 0".format(fore / 2)),
        joint("shoulder", "revolute", "base_link", "upper", limits=limits),
        joint("elbow", "revolute", "upper", "fore", xyz="{} 0 0".format(upper), limits=limits),
        "</robot>",
    ])


PLANAR_ARM = planar_arm()

ONE_JOINT = "".join([
    '<robot name="stick">', link("post"), link("stick", "1 0.1 0.1", xyz="0.5 0 0"),
    joint("swing", "revolute", "post", "stick", limits=(-1.0, 1.0)), "</robot>",
])

SPINNER = "".join([
    '<robot name="spinner">', link("hub"), link("blade", "1 0.1 0.1", xyz="0.5 0 0"),
    joint("spin", "continuous", "hub", "blade"), "</robot>",
])

ROVER = "".join([
    '<robot name="rover">',
    link("chassis", "0.4 0.3 0.2", tag="collision"),
    link("deck", "0.3 0.3 0.05"),
    link("mast", "0.6 0.08 0.08", xyz="0.3 0 0"),
    joint("deck_mount", "fixed", "chassis", "deck", xyz="0 0 0.15"),
    joint("mast_turn", "revolute", "deck", "mast", limits=(-2.0, 2.0)),
    "</robot>",
])


def bulky_robot(target_bytes):
    parts = ['<robot name="bulky">', link("base"), link("tip", "1 0.1 0.1", xyz="0.5 0 0"),
             joint("hinge", "revolute", "base", "tip", limits=(-3.0, 3.0))]
    size = sum(map(len, parts))
    index = 0
    while size < target_bytes:
        piece = link("sensor_{:06d}".format(index), "0.01 0.01 0.01") + joint(
            "sensor_mount_{:06d}".format(index), "fixed", "base", "sensor_{:06d}".format(index), xyz="0 0 {}".format(index * 1e-4))
        parts.append(piece)
        size += len(piece)
        index += 1
    parts.append("</robot>")
    return "".join(parts)


def scene(spheres=(), boundary=((-3.0, -3.0), (3.0, 3.0))):
    (x_min, y_min), (x_max, y_max) = boundary
    return {"boundary": {"min": [x_min, y_min, -1.0], "max": [x_max, y_max, 1.0]},
            "spheres": [{"center": list(center), "radius": radius} for center, radius in spheres]}


def configuration(positions):
    return {"name": list(positions), "position": list(positions.values())}


def connect():
    return Rosbridge(timeout=10.0)


def set_description(ros, value):
    reply = ros.call_service(SET_PARAM, {"name": "robot_description", "value": value})
    assert reply["result"] is True, reply
    return reply["values"]["version"]


def call_for_version(ros, service, args, version):
    deadline = time.monotonic() + PICKUP_TIMEOUT
    while True:
        reply = ros.call_service(service, args, timeout=30.0)
        if reply["values"].get("description_version", 0) >= version:
            return reply
        assert time.monotonic() < deadline, "no reply for description version {}: {}".format(version, reply)
        time.sleep(0.05)


def load(ros, urdf):
    version = set_description(ros, urdf)
    call_for_version(ros, CHECK, {"configuration": configuration({}), "scene": scene()}, version)
    return version


def plan(ros, start, goal, world, base_dofs=False, max_iterations=2000, **extra):
    args = {"start": configuration(start), "goal": configuration(goal), "scene": world,
            "base_dofs": base_dofs, "max_iterations": max_iterations}
    args.update(extra)
    return ros.call_service(PLAN_MOTION, args, timeout=30.0)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def segment_touches(a, b, center, radius):
    d = (b[0] - a[0], b[1] - a[1])
    length_squared = d[0] * d[0] + d[1] * d[1]
    t = 0.0 if length_squared == 0 else max(0.0, min(1.0, ((center[0] - a[0]) * d[0] + (center[1] - a[1]) * d[1]) / length_squared))
    return math.dist(center, (a[0] + t * d[0], a[1] + t * d[1])) <= radius


def check_2d_path(path, request):
    (x_min, y_min), (x_max, y_max) = request["boundary"]["min"], request["boundary"]["max"]
    assert len(path) >= 2, path
    assert math.dist(path[0], request["start"]) <= 1e-6 and math.dist(path[-1], request["goal"]) <= 1e-6, path
    for point in path:
        assert x_min <= point[0] <= x_max and y_min <= point[1] <= y_max, point
    for a, b in zip(path, path[1:]):
        for obstacle in request["obstacles"]:
            assert not segment_touches(a, b, obstacle["center"], obstacle["radius"]), (a, b, obstacle)


def matmul(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def rotation_about(axis, angle):
    norm = math.sqrt(sum(value * value for value in axis))
    x, y, z = (value / norm for value in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
            [0.0, 0.0, 0.0, 1.0]]


def translation(xyz):
    return [[1.0, 0.0, 0.0, xyz[0]], [0.0, 1.0, 0.0, xyz[1]], [0.0, 0.0, 1.0, xyz[2]], [0.0, 0.0, 0.0, 1.0]]


def origin_matrix(element):
    xyz = [float(v) for v in element.get("xyz", "0 0 0").split()] if element is not None else [0.0, 0.0, 0.0]
    rpy = [float(v) for v in element.get("rpy", "0 0 0").split()] if element is not None else [0.0, 0.0, 0.0]
    rotation = matmul(rotation_about((0, 0, 1), rpy[2]), matmul(rotation_about((0, 1, 0), rpy[1]), rotation_about((1, 0, 0), rpy[0])))
    return matmul(translation(xyz), rotation)


def apply(matrix, point):
    return [sum(matrix[r][k] * point[k] for k in range(3)) + matrix[r][3] for r in range(3)]


def corners(low, high):
    return [[(low, high)[(bits >> axis) & 1][axis] for axis in range(3)] for bits in range(8)]


class ReferenceModel:
    def __init__(self, urdf):
        root = ElementTree.fromstring(urdf)
        self.boxes = {}
        for element in root.findall("link"):
            placed = element.find("collision")
            if placed is None or placed.find("geometry") is None:
                placed = element.find("visual")
            if placed is None:
                continue
            shape = list(placed.find("geometry"))[0]
            if shape.tag == "box":
                half = [float(v) / 2 for v in shape.get("size").split()]
            elif shape.tag == "cylinder":
                r, length = float(shape.get("radius")), float(shape.get("length"))
                half = [r, r, length / 2]
            elif shape.tag == "sphere":
                half = [float(shape.get("radius"))] * 3
            else:
                continue
            moved = [apply(origin_matrix(placed.find("origin")), corner) for corner in corners([-h for h in half], half)]
            self.boxes[element.get("name")] = ([min(c[i] for c in moved) for i in range(3)], [max(c[i] for c in moved) for i in range(3)])
        self.joints = []
        for element in root.findall("joint"):
            limit = element.find("limit")
            axis = element.find("axis")
            self.joints.append({
                "name": element.get("name"), "type": element.get("type"),
                "parent": element.find("parent").get("link"), "child": element.find("child").get("link"),
                "origin": origin_matrix(element.find("origin")),
                "axis": [float(v) for v in axis.get("xyz").split()] if axis is not None else [1.0, 0.0, 0.0],
                "limits": (float(limit.get("lower", 0)), float(limit.get("upper", 0))) if limit is not None else None,
            })
        children = {j["child"] for j in self.joints}
        self.root = next(e.get("name") for e in root.findall("link") if e.get("name") not in children)
        self.base_links = {self.root}
        grew = True
        while grew:
            grew = False
            for j in self.joints:
                if j["type"] == "fixed" and j["parent"] in self.base_links and j["child"] not in self.base_links:
                    self.base_links.add(j["child"])
                    grew = True

    def poses(self, positions):
        base = matmul(translation([positions.get("base/x", 0.0), positions.get("base/y", 0.0), 0.0]),
                      rotation_about((0, 0, 1), positions.get("base/yaw", 0.0)))
        poses = {self.root: base}
        pending = list(self.joints)
        while pending:
            for j in list(pending):
                if j["parent"] in poses:
                    q = positions.get(j["name"], 0.0)
                    motion = translation([0.0, 0.0, 0.0])
                    if j["type"] in ("revolute", "continuous"):
                        motion = rotation_about(j["axis"], q)
                    elif j["type"] == "prismatic":
                        motion = translation([q * a for a in j["axis"]])
                    poses[j["child"]] = matmul(matmul(poses[j["parent"]], j["origin"]), motion)
                    pending.remove(j)
        return poses

    def reason(self, positions, world, base_free=False):
        for j in self.joints:
            if j["limits"] is not None and j["type"] != "fixed":
                q = positions.get(j["name"], 0.0)
                if q < j["limits"][0] or q > j["limits"][1]:
                    return "joint_limit"
        (x_min, y_min, _), (x_max, y_max, _) = world["boundary"]["min"], world["boundary"]["max"]
        if base_free and not (x_min <= positions.get("base/x", 0.0) <= x_max and y_min <= positions.get("base/y", 0.0) <= y_max):
            return "outside_boundary"
        poses = self.poses(positions)
        for name, (low, high) in self.boxes.items():
            if name in self.base_links:
                for corner in corners(low, high):
                    x, y, _ = apply(poses[name], corner)
                    if not (x_min <= x <= x_max and y_min <= y <= y_max):
                        return "outside_boundary"
        for name, (low, high) in self.boxes.items():
            pose = poses[name]
            for sphere in world["spheres"]:
                offset = [sphere["center"][i] - pose[i][3] for i in range(3)]
                local = [sum(pose[k][i] * offset[k] for k in range(3)) for i in range(3)]
                r = sphere["radius"]
                if all(low[i] - r <= local[i] <= high[i] + r for i in range(3)):
                    return "collision"
        return "valid"


def check_trajectory(model, reply, start, goal, world, base_free=False, circular=()):
    values = reply["values"]
    assert reply["result"] is True and values["found"] is True, reply
    names = values["trajectory"]["joint_names"]
    points = [point["positions"] for point in values["trajectory"]["points"]]
    assert len(set(names)) == len(names), names
    wrapped = set(circular) | ({"base/yaw"} if base_free else set())
    for name, target in ((n, start.get(n, 0.0)) for n in names):
        difference = points[0][names.index(name)] - target
        assert abs(wrap(difference) if name in wrapped else difference) <= 1e-6, (name, points[0])
    for name in names:
        difference = points[-1][names.index(name)] - goal.get(name, 0.0)
        assert abs(wrap(difference) if name in wrapped else difference) <= 1e-6, (name, points[-1])
    for a, b in zip(points, points[1:]):
        for index, name in enumerate(names):
            step = b[index] - a[index]
            assert abs(wrap(step) if name in wrapped else step) <= DENSITY + 1e-9, (name, a, b)
    for point in points:
        reason = model.reason(dict(zip(names, point)), world, base_free)
        assert reason == "valid", (reason, point)
    return names, points
