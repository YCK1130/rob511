use urdf_fk::transform::Vec3;
use urdf_fk::urdf::{parse_robot, Geometry, JointKind, Robot};

const SPEC_EXAMPLE: &str = r#"<?xml version="1.0"?>
<robot name="two_link_arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- links may come before or after the joints that use them -->
  <link name="base_link"/>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/>
    <child link="upper_arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
  </joint>
  <link name="upper_arm">
    <visual><geometry><cylinder radius="0.05" length="0.5"/></geometry></visual>
  </link>
  <joint name="elbow_mount" type="fixed">
    <parent link="upper_arm"/>
    <child link="forearm"/>
    <origin xyz="0.5 0 0" rpy="0 1.5707963267948966 0"/>
  </joint>
  <link name="forearm"/>
  <gazebo reference="forearm"><material>Gazebo/Grey</material></gazebo>
</robot>"#;

fn robot(body: &str) -> String {
    format!("<robot name=\"t\">{}</robot>", body)
}

fn chain(joint_type: &str, joint_body: &str) -> String {
    robot(&format!(
        r#"<link name="a"/><link name="b"/><joint name="j" type="{joint_type}"><parent link="a"/><child link="b"/>{joint_body}</joint>"#
    ))
}

fn with_visual(visual: &str) -> String {
    robot(&format!(r#"<link name="a">{visual}</link>"#))
}

fn accepted(text: &str) -> Robot {
    parse_robot(text).unwrap_or_else(|error| panic!("rejected: {error}\n{text}"))
}

fn assert_rejected(text: &str) {
    match parse_robot(text) {
        Ok(_) => panic!("accepted:\n{text}"),
        Err(error) => assert!(!error.is_empty(), "empty error for:\n{text}"),
    }
}

#[test]
fn spec_example_loads_with_computed_root() {
    let robot = accepted(SPEC_EXAMPLE);
    assert_eq!(robot.name, "two_link_arm");
    assert_eq!(robot.root_name(), "base_link");
    assert_eq!(robot.joints.len(), 2);
    let shoulder = &robot.joints[0];
    assert_eq!((shoulder.name.as_str(), shoulder.kind), ("shoulder", JointKind::Revolute));
    assert_eq!(shoulder.axis, Vec3::new(0.0, 0.0, 1.0));
    assert_eq!(shoulder.origin.translation, Vec3::new(0.0, 0.0, 0.1));
    assert_eq!(robot.links[1].visual.as_ref().unwrap().geometry, Geometry::Cylinder { radius: 0.05, length: 0.5 });
}

#[test]
fn defaults_apply_when_optional_parts_are_missing() {
    let robot = accepted(&format!(
        "<robot>{}</robot>",
        r#"<link name="a"/><link name="b"/><joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint>"#
    ));
    assert_eq!(robot.name, "robot");
    assert_eq!(robot.joints[0].axis, Vec3::UNIT_X);
    assert_eq!(robot.joints[0].origin.translation, Vec3::ZERO);
    let partial = accepted(&chain("prismatic", r#"<origin rpy="0 0 1"/><axis/><limit/>"#));
    assert_eq!(partial.joints[0].axis, Vec3::UNIT_X);
    assert_eq!(partial.joints[0].limit.map(|limit| (limit.lower, limit.upper)), Some((0.0, 0.0)));
}

#[test]
fn root_is_computed_not_assumed_first_and_joints_are_parent_first() {
    let robot = accepted(&robot(
        r#"<joint name="j2" type="fixed"><parent link="mid"/><child link="tip"/></joint>
           <link name="tip"/><link name="mid"/>
           <joint name="j1" type="fixed"><parent link="base"/><child link="mid"/></joint>
           <link name="base"/>"#,
    ));
    assert_eq!(robot.root_name(), "base");
    let names: Vec<&str> = robot.joints.iter().map(|joint| joint.name.as_str()).collect();
    assert_eq!(names, ["j1", "j2"]);
}

#[test]
fn single_link_robot_is_valid() {
    assert_eq!(accepted(&robot(r#"<link name="only"/>"#)).root_name(), "only");
}

#[test]
fn real_world_xml_variants_load_identically() {
    let plain = accepted(SPEC_EXAMPLE);
    let variants = [
        format!("\n \t {}", SPEC_EXAMPLE),
        SPEC_EXAMPLE.replace('\n', "\r\n"),
        SPEC_EXAMPLE.replace('"', "'"),
        SPEC_EXAMPLE.replace("<?xml version=\"1.0\"?>", "<?xml version=\"1.0\" encoding=\"UTF-8\"?><?pi data?><!-- <joint name=\"x\" type=\"floating\"> -->"),
        SPEC_EXAMPLE.replace(r#"xmlns:xacro="http://www.ros.org/wiki/xacro""#, r#"xmlns="http://example.com/urdf""#),
        SPEC_EXAMPLE.replace("<link name=\"forearm\"/>", "<link name=\"forearm\"></link>"),
        SPEC_EXAMPLE.replace("xyz=\"0.5 0 0\"", "xyz=\"  0.5\t\n0   0 \""),
        SPEC_EXAMPLE.replace("<material>Gazebo/Grey</material>", "<![CDATA[<joint name=\"ghost\"/>]]><joint name=\"hollow\"/>"),
        SPEC_EXAMPLE.replace("</robot>", "<transmission><joint name=\"shoulder\"><hardwareInterface/></joint></transmission></robot>"),
    ];
    for variant in &variants {
        let robot = accepted(variant);
        assert_eq!(robot.joints, plain.joints, "{variant}");
        assert_eq!(robot.root_name(), "base_link");
    }
}

#[test]
fn names_are_compared_after_entity_decoding() {
    let robot = accepted(&robot(
        r#"<link name="a&amp;b"/><link name="&#x41;&lt;"/>
           <joint name="j&quot;" type="fixed"><parent link="a&#38;b"/><child link="A&lt;"/></joint>"#,
    ));
    assert_eq!(robot.root_name(), "a&b");
    assert_eq!(robot.joints[0].name, "j\"");
    assert_eq!(robot.link_name(robot.joints[0].child), "A<");
}

#[test]
fn unknown_elements_collisions_and_later_visuals_are_ignored() {
    accepted(&robot(
        r#"<link name="a">
             <inertial><mass value="oops"/></inertial>
             <collision><geometry><capsule/></geometry></collision>
             <visual><origin xyz="1 2 3"/><geometry><box size="1 1 1"/></geometry><material name="m"/></visual>
             <visual><geometry><capsule/></geometry></visual>
           </link>
           <link name="b"/>
           <joint name="j" type="continuous" extra="x"><parent link="a"/><child link="b"/>
             <limit lower="bad"/><mimic joint="k"/><safety_controller/><calibration/><dynamics damping="1"/>
           </joint>
           <unknown><link name="ghost"/></unknown>"#,
    ));
}

#[test]
fn fixed_joint_ignores_axis_and_limit_but_still_parses_axis() {
    accepted(&chain("fixed", r#"<axis xyz="0 0 0"/><limit lower="nope"/>"#));
    assert_rejected(&chain("fixed", r#"<axis xyz="0 0"/>"#));
}

#[test]
fn visual_shapes_each_load() {
    for (visual, expected) in [
        (r#"<box size="1 2 3"/>"#, Geometry::Box { size: Vec3::new(1.0, 2.0, 3.0) }),
        (r#"<cylinder radius=" .5 " length="2"/>"#, Geometry::Cylinder { radius: 0.5, length: 2.0 }),
        (r#"<sphere radius="1e-1"/>"#, Geometry::Sphere { radius: 0.1 }),
        (r#"<mesh filename="package://x/y.dae"/>"#, Geometry::Mesh { filename: "package://x/y.dae".into(), scale: Vec3::new(1.0, 1.0, 1.0) }),
        (r#"<mesh filename="m.stl" scale="2 2 2"/>"#, Geometry::Mesh { filename: "m.stl".into(), scale: Vec3::new(2.0, 2.0, 2.0) }),
    ] {
        let robot = accepted(&with_visual(&format!("<visual><geometry>{visual}</geometry></visual>")));
        assert_eq!(robot.links[0].visual.as_ref().unwrap().geometry, expected);
    }
}

#[test]
fn rx200_loads_unmodified() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/robots/rx200/rx200.urdf")).unwrap();
    let robot = accepted(&text);
    assert_eq!(robot.root_name(), "rx200/base_link");
    assert_eq!(robot.joints.len(), 12);
    assert_eq!(robot.links.len(), 13);
}

#[test]
fn rule_1_not_xml_or_not_robot() {
    for text in ["", "   \n\t", "not xml", "<robot>", "<robot></rob>", "<link name=\"a\"/>", "<robot/><robot/>"] {
        assert_rejected(text);
    }
}

#[test]
fn rule_2_no_direct_child_link() {
    assert_rejected("<robot/>");
    assert_rejected(&robot(r#"<gazebo><link name="a"/></gazebo>"#));
}

#[test]
fn rule_3_missing_names_types_parent_or_child() {
    assert_rejected(&robot(r#"<link/>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint type="fixed"><parent link="a"/><child link="b"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j"><parent link="a"/><child link="b"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j" type="fixed"><child link="b"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j" type="fixed"><parent link="a"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j" type="fixed"><parent/><child link="b"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j" type="fixed"><parent link="a"/><child name="b"/></joint>"#));
}

#[test]
fn rule_4_unsupported_joint_types() {
    for joint_type in ["floating", "planar", "Revolute", "FIXED", "", "ball"] {
        assert_rejected(&chain(joint_type, r#"<limit lower="0" upper="1"/>"#));
    }
}

#[test]
fn rule_5_parent_or_child_not_a_link() {
    assert_rejected(&robot(r#"<link name="a"/><joint name="j" type="fixed"><parent link="a"/><child link="ghost"/></joint>"#));
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/><joint name="j" type="fixed"><parent link="ghost"/><child link="b"/></joint>"#));
}

#[test]
fn rule_6_not_exactly_one_root() {
    assert_rejected(&robot(r#"<link name="a"/><link name="b"/>"#));
    assert_rejected(&robot(
        r#"<link name="a"/><link name="b"/>
           <joint name="j1" type="fixed"><parent link="a"/><child link="b"/></joint>
           <joint name="j2" type="fixed"><parent link="b"/><child link="a"/></joint>"#,
    ));
}

#[test]
fn rule_7_limits_on_revolute_and_prismatic() {
    assert_rejected(&chain("revolute", ""));
    assert_rejected(&chain("prismatic", ""));
    assert_rejected(&chain("revolute", r#"<limit lower="low" upper="1"/>"#));
    assert_rejected(&chain("prismatic", r#"<limit lower="0" upper=""/>"#));
    accepted(&chain("continuous", ""));
    accepted(&chain("continuous", r#"<limit lower="low"/>"#));
}

#[test]
fn rule_8_malformed_vectors_or_numbers() {
    for body in [
        r#"<origin xyz="1 2"/>"#,
        r#"<origin rpy="1 2 3 4"/>"#,
        r#"<origin xyz=""/>"#,
        r#"<origin xyz="0,0,1"/>"#,
        r#"<origin rpy="0 0 two"/>"#,
        r#"<axis xyz="1 0"/>"#,
        r#"<axis xyz="1_000 0 0"/>"#,
    ] {
        assert_rejected(&chain("continuous", body));
    }
    assert_rejected(&with_visual(r#"<visual><geometry><box size="1 1"/></geometry></visual>"#));
    assert_rejected(&with_visual(r#"<visual><geometry><mesh filename="m" scale="1 1 x"/></geometry></visual>"#));
}

#[test]
fn rule_9_invalid_first_visual() {
    for visual in [
        "<visual/>",
        "<visual><geometry/></visual>",
        "<visual><geometry><capsule radius=\"1\" length=\"1\"/></geometry></visual>",
        "<visual><geometry><box/></geometry></visual>",
        "<visual><geometry><cylinder radius=\"1\"/></geometry></visual>",
        "<visual><geometry><cylinder length=\"1\" radius=\"r\"/></geometry></visual>",
        "<visual><geometry><sphere/></geometry></visual>",
        "<visual><geometry><mesh/></geometry></visual>",
        "<visual><origin xyz=\"1 2\"/><geometry><sphere radius=\"1\"/></geometry></visual>",
    ] {
        assert_rejected(&with_visual(visual));
    }
}

#[test]
fn unspecified_inputs_are_rejected_without_crashing() {
    assert_rejected(&robot(r#"<link name="a"/><link name="a"/>"#));
    assert_rejected(&robot(
        r#"<link name="a"/><link name="b"/><link name="c"/>
           <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
           <joint name="j" type="fixed"><parent link="a"/><child link="c"/></joint>"#,
    ));
    assert_rejected(&robot(r#"<link name="a"/><joint name="j" type="fixed"><parent link="a"/><child link="a"/></joint>"#));
    assert_rejected(&robot(
        r#"<link name="a"/><link name="b"/><link name="c"/>
           <joint name="j1" type="fixed"><parent link="a"/><child link="c"/></joint>
           <joint name="j2" type="fixed"><parent link="b"/><child link="c"/></joint>"#,
    ));
    assert_rejected(&robot(
        r#"<link name="root"/><link name="b"/><link name="c"/>
           <joint name="j1" type="fixed"><parent link="b"/><child link="c"/></joint>
           <joint name="j2" type="fixed"><parent link="c"/><child link="b"/></joint>"#,
    ));
    for joint_type in ["revolute", "continuous", "prismatic"] {
        assert_rejected(&chain(joint_type, r#"<axis xyz="0 0 0"/><limit/>"#));
    }
    for text in ["<robot>&custom;</robot>", "<robot><xacro:link name=\"a\"/></robot>", "\u{feff}<robot><link name=\"a\"/></robot>"] {
        let _ = parse_robot(text);
    }
}
