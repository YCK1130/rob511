import support
from support import rejected
from urdf_fk.lib.errors import Rejected
from urdf_fk.transform import UNIT_X, ZERO, Vec3
from urdf_fk.urdf import Box, Cylinder, Mesh, Sphere, parse_number, parse_robot, parse_vec3

SPEC_EXAMPLE = support.TWO_LINK_ARM.replace(
    '<link name="forearm"/>', '<link name="forearm"/>\n  <gazebo reference="forearm"><material>Gazebo/Grey</material></gazebo>')


def robot(body):
    return '<robot name="t">{}</robot>'.format(body)


def chain(joint_type, joint_body):
    return robot('<link name="a"/><link name="b"/><joint name="j" type="{}"><parent link="a"/><child link="b"/>{}</joint>'.format(joint_type, joint_body))


def with_visual(visual):
    return robot('<link name="a">{}</link>'.format(visual))


def test_number_and_vector_spellings():
    for text, expected in [("1", 1.0), ("-0.5", -0.5), (".25", 0.25), ("3.", 3.0), ("+1", 1.0), ("1.5e-1", 0.15),
                           ("-2E+0", -2.0), ("1e-400", 0.0), ("007", 7.0)]:
        assert parse_number(text) == expected, text
    for text in ["", ".", "+", "e5", "1e", "1e+", "two", "x", "1_000", "0,5", "1.2.3", "--1", "inf", "nan",
                 "infinity", "0x10", "1e999", " 1", "1 ", "١"]:
        assert parse_number(text) is None, repr(text)
    assert parse_vec3(" \t1\r\n-2   .5 ") == Vec3(1.0, -2.0, 0.5)
    for text in ["1 2", "1 2 3 4", "", "0,0,1", "1 2 three", "1 2 3"]:
        try:
            parse_vec3(text)
        except Rejected:
            continue
        raise AssertionError(repr(text))


def test_spec_example_defaults_and_computed_root():
    arm = parse_robot(SPEC_EXAMPLE)
    assert (arm.name, arm.root_name(), len(arm.joints)) == ("two_link_arm", "base_link", 2), arm
    shoulder = arm.joints[0]
    assert (shoulder.name, shoulder.kind, shoulder.axis) == ("shoulder", "revolute", Vec3(0.0, 0.0, 1.0)), shoulder
    assert shoulder.origin.translation == Vec3(0.0, 0.0, 0.1) and (shoulder.limit.lower, shoulder.limit.upper) == (-3.14, 3.14)
    assert arm.links[1].visual.geometry == Cylinder(0.05, 0.5)
    bare = parse_robot('<robot><link name="a"/><link name="b"/><joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint></robot>')
    assert (bare.name, bare.joints[0].axis, bare.joints[0].origin.translation, bare.joints[0].limit) == ("robot", UNIT_X, ZERO, None)
    partial = parse_robot(chain("prismatic", '<origin rpy="0 0 1"/><axis/><limit/>'))
    assert partial.joints[0].axis == UNIT_X and (partial.joints[0].limit.lower, partial.joints[0].limit.upper) == (0.0, 0.0)
    shuffled = parse_robot(robot('<joint name="j2" type="fixed"><parent link="mid"/><child link="tip"/></joint><link name="tip"/><link name="mid"/>'
                                 '<joint name="j1" type="fixed"><parent link="base"/><child link="mid"/></joint><link name="base"/>'))
    assert shuffled.root_name() == "base" and [joint.name for joint in shuffled.joints] == ["j1", "j2"]
    assert parse_robot(robot('<link name="only"/>')).root_name() == "only"


def test_real_world_xml_variants_and_entities_load_identically():
    plain = parse_robot(SPEC_EXAMPLE)
    variants = [
        "\n \t " + SPEC_EXAMPLE,
        "﻿" + SPEC_EXAMPLE,
        SPEC_EXAMPLE.replace("\n", "\r\n"),
        SPEC_EXAMPLE.replace('"', "'"),
        SPEC_EXAMPLE.replace('<?xml version="1.0"?>', '<?xml version="1.0" encoding="UTF-8"?><?pi data?><!-- <joint name="x" type="floating"> -->'),
        SPEC_EXAMPLE.replace('xmlns:xacro="http://www.ros.org/wiki/xacro"', 'xmlns="http://example.com/urdf"'),
        SPEC_EXAMPLE.replace('<link name="forearm"/>', '<link name="forearm"></link>'),
        SPEC_EXAMPLE.replace('xyz="0.5 0 0"', 'xyz="  0.5\t\n0   0 "'),
        SPEC_EXAMPLE.replace("<material>Gazebo/Grey</material>", '<![CDATA[<joint name="ghost"/>]]><joint name="hollow"/>'),
        SPEC_EXAMPLE.replace("</robot>", '<transmission><joint name="shoulder"><hardwareInterface/></joint></transmission></robot>'),
    ]
    for variant in variants:
        loaded = parse_robot(variant)
        assert loaded.joints == plain.joints and loaded.root_name() == "base_link", variant
    entities = parse_robot(robot('<link name="a&amp;b"/><link name="&#x41;&lt;"/><joint name="j&quot;" type="fixed"><parent link="a&#38;b"/><child link="A&lt;"/></joint>'))
    assert (entities.root_name(), entities.joints[0].name, entities.link_name(entities.joints[0].child)) == ("a&b", 'j"', "A<")


def test_ignored_elements_and_first_visual_shapes():
    parse_robot(robot('''<link name="a"><inertial><mass value="oops"/></inertial><collision><geometry><capsule/></geometry></collision>
        <visual><origin xyz="1 2 3"/><geometry><box size="1 1 1"/></geometry><material name="m"/></visual>
        <visual><geometry><capsule/></geometry></visual></link><link name="b"/>
        <joint name="j" type="continuous" extra="x"><parent link="a"/><child link="b"/><limit lower="bad"/><mimic joint="k"/><dynamics damping="1"/></joint>
        <unknown><link name="ghost"/></unknown>'''))
    parse_robot(chain("fixed", '<axis xyz="0 0 0"/><limit lower="nope"/>'))
    assert rejected(chain("fixed", '<axis xyz="0 0"/>'))
    for visual, expected in [('<box size="1 2 3"/>', Box(Vec3(1.0, 2.0, 3.0))), ('<cylinder radius=" .5 " length="2"/>', Cylinder(0.5, 2.0)),
                             ('<sphere radius="1e-1"/>', Sphere(0.1)), ('<mesh filename="package://x/y.dae"/>', Mesh("package://x/y.dae", Vec3(1.0, 1.0, 1.0))),
                             ('<mesh filename="m.stl" scale="2 2 2"/>', Mesh("m.stl", Vec3(2.0, 2.0, 2.0)))]:
        loaded = parse_robot(with_visual("<visual><geometry>{}</geometry></visual>".format(visual)))
        assert loaded.links[0].visual.geometry == expected, visual


def test_rejection_rules_one_to_nine():
    link_pair = '<link name="a"/><link name="b"/>'
    cases = ["", "   \n\t", "not xml", "<robot>", "<robot></rob>", '<link name="a"/>', "<robot/><robot/>",
             "<robot/>", robot('<gazebo><link name="a"/></gazebo>'), robot("<link/>"),
             robot(link_pair + '<joint type="fixed"><parent link="a"/><child link="b"/></joint>'),
             robot(link_pair + '<joint name="j"><parent link="a"/><child link="b"/></joint>'),
             robot(link_pair + '<joint name="j" type="fixed"><child link="b"/></joint>'),
             robot(link_pair + '<joint name="j" type="fixed"><parent link="a"/></joint>'),
             robot(link_pair + '<joint name="j" type="fixed"><parent/><child link="b"/></joint>'),
             robot(link_pair + '<joint name="j" type="fixed"><parent link="a"/><child name="b"/></joint>'),
             robot('<link name="a"/><joint name="j" type="fixed"><parent link="a"/><child link="ghost"/></joint>'),
             robot(link_pair + '<joint name="j" type="fixed"><parent link="ghost"/><child link="b"/></joint>'),
             robot(link_pair),
             robot(link_pair + '<joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint><joint name="j2" type="fixed"><parent link="b"/><child link="a"/></joint>'),
             chain("revolute", ""), chain("prismatic", ""), chain("revolute", '<limit lower="low" upper="1"/>'),
             chain("prismatic", '<limit lower="0" upper=""/>')]
    cases += [chain(kind, '<limit lower="0" upper="1"/>') for kind in ["floating", "planar", "Revolute", "FIXED", "", "ball"]]
    cases += [chain("continuous", body) for body in ['<origin xyz="1 2"/>', '<origin rpy="1 2 3 4"/>', '<origin xyz=""/>',
                                                       '<origin xyz="0,0,1"/>', '<origin rpy="0 0 two"/>', '<axis xyz="1 0"/>', '<axis xyz="1_000 0 0"/>']]
    cases += [with_visual(visual) for visual in [
        '<visual><geometry><box size="1 1"/></geometry></visual>', '<visual><geometry><mesh filename="m" scale="1 1 x"/></geometry></visual>',
        "<visual/>", "<visual><geometry/></visual>", '<visual><geometry><capsule radius="1" length="1"/></geometry></visual>',
        "<visual><geometry><box/></geometry></visual>", '<visual><geometry><cylinder radius="1"/></geometry></visual>',
        '<visual><geometry><cylinder length="1" radius="r"/></geometry></visual>', "<visual><geometry><sphere/></geometry></visual>",
        "<visual><geometry><mesh/></geometry></visual>", '<visual><origin xyz="1 2"/><geometry><sphere radius="1"/></geometry></visual>']]
    for case in cases:
        assert rejected(case), case
    assert not rejected(chain("continuous", "")) and not rejected(chain("continuous", '<limit lower="low"/>'))


def test_duplicates_cycles_and_odd_inputs_are_rejected_without_crashing():
    cases = [
        robot('<link name="a"/><link name="a"/>'),
        robot('<link name="a"/><link name="b"/><link name="c"/><joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint><joint name="j" type="fixed"><parent link="a"/><child link="c"/></joint>'),
        robot('<link name="a"/><joint name="j" type="fixed"><parent link="a"/><child link="a"/></joint>'),
        robot('<link name="a"/><link name="b"/><link name="c"/><joint name="j1" type="fixed"><parent link="a"/><child link="c"/></joint><joint name="j2" type="fixed"><parent link="b"/><child link="c"/></joint>'),
        robot('<link name="root"/><link name="b"/><link name="c"/><joint name="j1" type="fixed"><parent link="b"/><child link="c"/></joint><joint name="j2" type="fixed"><parent link="c"/><child link="b"/></joint>'),
    ]
    cases += [chain(kind, '<axis xyz="0 0 0"/><limit/>') for kind in ("revolute", "continuous", "prismatic")]
    for case in cases:
        assert rejected(case), case
    for text in ["<robot>&custom;</robot>", '<robot><xacro:link name="a"/></robot>', '<!DOCTYPE robot [<!ENTITY n "a">]><robot><link name="&n;"/></robot>']:
        try:
            parse_robot(text)
        except Rejected:
            pass


def test_fetch_parses_with_expected_tree():
    fetch = parse_robot(support.fetch_urdf())
    assert (fetch.root_name(), len(fetch.joints), len(fetch.links)) == ("base_link", 25, 26), fetch.name
    assert all(fetch.joints.index(joint) > fetch.joints.index(parent)
               for joint in fetch.joints for parent in fetch.joints if parent.child == joint.parent)
