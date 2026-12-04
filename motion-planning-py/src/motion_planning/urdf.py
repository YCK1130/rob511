import re
import xml.etree.ElementTree as ElementTree
from collections import deque
from dataclasses import dataclass
from typing import List, Optional, Union

from motion_planning.lib.errors import Rejected
from motion_planning.transform import IDENTITY, UNIT_X, ZERO, Transform, Vec3

XML_WHITESPACE = " \t\r\n"
JOINT_KINDS = ("revolute", "continuous", "prismatic", "fixed")
LIMITED_KINDS = ("revolute", "prismatic")
DECIMAL_LITERAL = re.compile(r"[+-]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")
WHITESPACE_RUN = re.compile(r"[ \t\r\n]+")


@dataclass
class Limit:
    lower: float
    upper: float


@dataclass
class Joint:
    name: str
    kind: str
    parent: int
    child: int
    origin: Transform
    axis: Vec3
    limit: Optional[Limit]

    def is_movable(self):
        return self.kind != "fixed"


@dataclass
class Box:
    size: Vec3


@dataclass
class Cylinder:
    radius: float
    length: float


@dataclass
class Sphere:
    radius: float


@dataclass
class Mesh:
    filename: str
    scale: Vec3


@dataclass
class PlacedGeometry:
    origin: Transform
    geometry: Union[Box, Cylinder, Sphere, Mesh]


@dataclass
class Link:
    name: str
    visual: Optional[PlacedGeometry]
    collision: Optional[PlacedGeometry]

    def collision_shape(self):
        placed = self.collision if self.collision is not None else self.visual
        if placed is None or isinstance(placed.geometry, Mesh):
            return None
        return placed


@dataclass
class Robot:
    name: str
    root: int
    links: List[Link]
    joints: List[Joint]

    def root_name(self):
        return self.links[self.root].name

    def link_name(self, link_id):
        return self.links[link_id].name

    def link_id(self, name):
        for index, link in enumerate(self.links):
            if link.name == name:
                return index
        return None

    def movable_joints(self):
        return [joint for joint in self.joints if joint.is_movable()]


def local_name(element):
    return element.tag.rsplit("}", 1)[-1] if isinstance(element.tag, str) else ""


def elements(node, tag):
    return [child for child in node if local_name(child) == tag]


def first_element(node, tag):
    matches = elements(node, tag)
    return matches[0] if matches else None


def parse_robot(text):
    text = text.lstrip("﻿").lstrip(XML_WHITESPACE)
    if not text.rstrip(XML_WHITESPACE):
        raise Rejected("robot description is empty")
    try:
        robot = ElementTree.fromstring(text)
    except ElementTree.ParseError as error:
        raise Rejected("malformed XML: {}".format(error)) from None
    if local_name(robot) != "robot":
        raise Rejected("root element is <{}>, not <robot>".format(local_name(robot)))
    links = parse_links(robot)
    link_ids = index_links(links)
    unresolved = parse_joints(robot)
    joints = resolve_joints(unresolved, link_ids)
    root, ordered = order_tree(links, joints)
    return Robot(robot.get("name", "robot"), root, links, ordered)


def parse_links(robot):
    links = [parse_link(node) for node in elements(robot, "link")]
    if not links:
        raise Rejected("<robot> has no <link>")
    return links


def parse_link(node):
    name = node.get("name")
    if name is None:
        raise Rejected("a <link> has no name")
    try:
        return Link(name, optional_placed(node, "visual"), optional_placed(node, "collision"))
    except Rejected as error:
        raise Rejected("link '{}': {}".format(name, error)) from None


def optional_placed(node, tag):
    element = first_element(node, tag)
    return None if element is None else parse_placed(element, tag)


def parse_placed(node, tag):
    origin = parse_origin(node)
    geometry = first_element(node, "geometry")
    if geometry is None:
        raise Rejected("first <{}> has no <geometry>".format(tag))
    shapes = list(geometry)
    if not shapes:
        raise Rejected("<geometry> is empty")
    return PlacedGeometry(origin, parse_geometry(shapes[0]))


def parse_geometry(shape):
    kind = local_name(shape)
    if kind == "box":
        return Box(required_vec3(shape, "size"))
    if kind == "cylinder":
        return Cylinder(required_scalar(shape, "radius"), required_scalar(shape, "length"))
    if kind == "sphere":
        return Sphere(required_scalar(shape, "radius"))
    if kind == "mesh":
        filename = shape.get("filename")
        if filename is None:
            raise Rejected("<mesh> has no filename")
        scale = optional_vec3(shape, "scale")
        return Mesh(filename, scale if scale is not None else Vec3(1.0, 1.0, 1.0))
    raise Rejected("unsupported geometry <{}>".format(kind))


def index_links(links):
    ids = {}
    for index, link in enumerate(links):
        if link.name in ids:
            raise Rejected("duplicate link '{}'".format(link.name))
        ids[link.name] = index
    return ids


def parse_joints(robot):
    joints = [parse_joint(node) for node in elements(robot, "joint")]
    seen = set()
    for joint, _, _ in joints:
        if joint.name in seen:
            raise Rejected("duplicate joint '{}'".format(joint.name))
        seen.add(joint.name)
    return joints


def parse_joint(node):
    name = node.get("name")
    if name is None:
        raise Rejected("a <joint> has no name")
    try:
        kind = node.get("type")
        if kind is None:
            raise Rejected("no type")
        if kind not in JOINT_KINDS:
            raise Rejected("unsupported type '{}'".format(kind))
        parent_name = linked_name(node, "parent")
        child_name = linked_name(node, "child")
        origin = parse_origin(node)
        axis = parse_axis(node, kind)
        limit = parse_limit(node, kind)
    except Rejected as error:
        raise Rejected("joint '{}': {}".format(name, error)) from None
    return Joint(name, kind, -1, -1, origin, axis, limit), parent_name, child_name


def linked_name(joint, tag):
    element = first_element(joint, tag)
    link = element.get("link") if element is not None else None
    if link is None:
        raise Rejected('no <{} link="...">'.format(tag))
    return link


def parse_origin(node):
    origin = first_element(node, "origin")
    if origin is None:
        return IDENTITY
    xyz = optional_vec3(origin, "xyz")
    rpy = optional_vec3(origin, "rpy")
    return Transform.from_xyz_rpy(xyz if xyz is not None else ZERO, rpy if rpy is not None else ZERO)


def parse_axis(joint, kind):
    axis_node = first_element(joint, "axis")
    axis = optional_vec3(axis_node, "xyz") if axis_node is not None else None
    if axis is None:
        axis = UNIT_X
    if kind != "fixed" and axis.normalized() is None:
        raise Rejected("axis has zero length")
    return axis


def parse_limit(joint, kind):
    if kind not in LIMITED_KINDS:
        return None
    limit = first_element(joint, "limit")
    if limit is None:
        raise Rejected("no <limit>")
    lower = optional_scalar(limit, "lower")
    upper = optional_scalar(limit, "upper")
    return Limit(0.0 if lower is None else lower, 0.0 if upper is None else upper)


def resolve_joints(unresolved, link_ids):
    joints = []
    for joint, parent_name, child_name in unresolved:
        for link_name in (parent_name, child_name):
            if link_name not in link_ids:
                raise Rejected("joint '{}': unknown link '{}'".format(joint.name, link_name))
        joint.parent = link_ids[parent_name]
        joint.child = link_ids[child_name]
        if joint.parent == joint.child:
            raise Rejected("joint '{}': parent and child are the same link".format(joint.name))
        joints.append(joint)
    return joints


def order_tree(links, joints):
    parent_joint = [None] * len(links)
    for index, joint in enumerate(joints):
        if parent_joint[joint.child] is not None:
            raise Rejected("link '{}' is the child of two joints".format(links[joint.child].name))
        parent_joint[joint.child] = index
    roots = [link_id for link_id in range(len(links)) if parent_joint[link_id] is None]
    if not roots:
        raise Rejected("robot has no root link")
    if len(roots) > 1:
        raise Rejected("robot has several root links: {}".format(", ".join(links[link_id].name for link_id in roots)))
    root = roots[0]

    children_of = [[] for _ in links]
    for index, joint in enumerate(joints):
        children_of[joint.parent].append(index)
    order = []
    queue = deque([root])
    while queue:
        link_id = queue.popleft()
        for index in children_of[link_id]:
            order.append(index)
            queue.append(joints[index].child)
    if len(order) != len(joints):
        raise Rejected("some links are not reachable from the root")
    return root, [joints[index] for index in order]


def optional_vec3(node, attribute):
    text = node.get(attribute)
    if text is None:
        return None
    try:
        return parse_vec3(text)
    except Rejected as error:
        raise Rejected('{}="{}": {}'.format(attribute, text, error)) from None


def required_vec3(node, attribute):
    value = optional_vec3(node, attribute)
    if value is None:
        raise Rejected("<{}> has no {}".format(local_name(node), attribute))
    return value


def optional_scalar(node, attribute):
    text = node.get(attribute)
    if text is None:
        return None
    value = parse_number(text.strip(XML_WHITESPACE))
    if value is None:
        raise Rejected('{}="{}" is not a number'.format(attribute, text))
    return value


def required_scalar(node, attribute):
    value = optional_scalar(node, attribute)
    if value is None:
        raise Rejected("<{}> has no {}".format(local_name(node), attribute))
    return value


def parse_vec3(text):
    tokens = [token for token in WHITESPACE_RUN.split(text) if token]
    if len(tokens) != 3:
        raise Rejected("expected 3 numbers, found {}".format(len(tokens)))
    values = []
    for token in tokens:
        value = parse_number(token)
        if value is None:
            raise Rejected("'{}' is not a number".format(token))
        values.append(value)
    return Vec3(*values)


def parse_number(token):
    if not DECIMAL_LITERAL.fullmatch(token):
        return None
    value = float(token)
    if value != value or value in (float("inf"), float("-inf")):
        return None
    return value
