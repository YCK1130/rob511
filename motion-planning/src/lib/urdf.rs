use crate::transform::{Transform, Vec3};
use roxmltree::{Document, Node, ParsingOptions};
use std::collections::{HashMap, HashSet, VecDeque};

pub type LinkId = usize;

const XML_WHITESPACE: [char; 4] = [' ', '\t', '\r', '\n'];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointKind {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
}

impl JointKind {
    fn parse(text: &str) -> Option<JointKind> {
        match text {
            "revolute" => Some(JointKind::Revolute),
            "continuous" => Some(JointKind::Continuous),
            "prismatic" => Some(JointKind::Prismatic),
            "fixed" => Some(JointKind::Fixed),
            _ => None,
        }
    }

    pub fn is_movable(self) -> bool {
        self != JointKind::Fixed
    }

    fn requires_limit(self) -> bool {
        matches!(self, JointKind::Revolute | JointKind::Prismatic)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limit {
    pub lower: f64,
    pub upper: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    pub parent: LinkId,
    pub child: LinkId,
    pub origin: Transform,
    pub axis: Vec3,
    pub limit: Option<Limit>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Geometry {
    Box { size: Vec3 },
    Cylinder { radius: f64, length: f64 },
    Sphere { radius: f64 },
    Mesh { filename: String, scale: Vec3 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlacedGeometry {
    pub origin: Transform,
    pub geometry: Geometry,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    pub name: String,
    pub visual: Option<PlacedGeometry>,
    pub collision: Option<PlacedGeometry>,
}

impl Link {
    pub fn collision_shape(&self) -> Option<&PlacedGeometry> {
        self.collision.as_ref().or(self.visual.as_ref()).filter(|placed| !matches!(placed.geometry, Geometry::Mesh { .. }))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Robot {
    pub name: String,
    pub root: LinkId,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
}

impl Robot {
    pub fn root_name(&self) -> &str {
        &self.links[self.root].name
    }

    pub fn link_name(&self, id: LinkId) -> &str {
        &self.links[id].name
    }

    pub fn movable_joints(&self) -> impl Iterator<Item = &Joint> {
        self.joints.iter().filter(|joint| joint.kind.is_movable())
    }
}

struct UnresolvedJoint {
    joint: Joint,
    parent_name: String,
    child_name: String,
}

pub fn parse_robot(text: &str) -> Result<Robot, String> {
    let text = text.trim_start_matches(XML_WHITESPACE);
    if text.trim_end_matches(XML_WHITESPACE).is_empty() {
        return Err("robot description is empty".into());
    }
    let options = ParsingOptions { allow_dtd: true, ..Default::default() };
    let document = Document::parse_with_options(text, options).map_err(|error| format!("malformed XML: {}", error))?;
    let robot = document.root_element();
    if robot.tag_name().name() != "robot" {
        return Err(format!("root element is <{}>, not <robot>", robot.tag_name().name()));
    }

    let links = parse_links(robot)?;
    let link_ids = index_links(&links)?;
    let unresolved = parse_joints(robot)?;
    let joints = resolve_joints(unresolved, &link_ids)?;
    let (root, joints) = order_tree(&links, joints)?;

    Ok(Robot { name: robot.attribute("name").unwrap_or("robot").to_string(), root, links, joints })
}

fn elements<'a, 'input: 'a>(node: Node<'a, 'input>, tag: &'a str) -> impl Iterator<Item = Node<'a, 'input>> + 'a {
    node.children().filter(move |child| child.is_element() && child.tag_name().name() == tag)
}

fn first_element<'a, 'input: 'a>(node: Node<'a, 'input>, tag: &'a str) -> Option<Node<'a, 'input>> {
    elements(node, tag).next()
}

fn parse_links(robot: Node) -> Result<Vec<Link>, String> {
    let links: Vec<Link> = elements(robot, "link").map(parse_link).collect::<Result<_, _>>()?;
    if links.is_empty() {
        return Err("<robot> has no <link>".into());
    }
    Ok(links)
}

fn parse_link(node: Node) -> Result<Link, String> {
    let name = node.attribute("name").ok_or("a <link> has no name")?.to_string();
    let in_link = |error: String| format!("link '{}': {}", name, error);
    let visual = first_element(node, "visual").map(|element| parse_placed(element, "visual")).transpose().map_err(in_link)?;
    let collision = first_element(node, "collision").map(|element| parse_placed(element, "collision")).transpose().map_err(in_link)?;
    Ok(Link { name, visual, collision })
}

fn parse_placed(node: Node, tag: &str) -> Result<PlacedGeometry, String> {
    let origin = parse_origin(node)?;
    let geometry = first_element(node, "geometry").ok_or_else(|| format!("first <{}> has no <geometry>", tag))?;
    let shape = geometry.children().find(Node::is_element).ok_or("<geometry> is empty")?;
    Ok(PlacedGeometry { origin, geometry: parse_geometry(shape)? })
}

fn parse_geometry(shape: Node) -> Result<Geometry, String> {
    match shape.tag_name().name() {
        "box" => Ok(Geometry::Box { size: required_vec3(shape, "size")? }),
        "cylinder" => Ok(Geometry::Cylinder { radius: required_scalar(shape, "radius")?, length: required_scalar(shape, "length")? }),
        "sphere" => Ok(Geometry::Sphere { radius: required_scalar(shape, "radius")? }),
        "mesh" => Ok(Geometry::Mesh {
            filename: shape.attribute("filename").ok_or("<mesh> has no filename")?.to_string(),
            scale: optional_vec3(shape, "scale")?.unwrap_or(Vec3::new(1.0, 1.0, 1.0)),
        }),
        other => Err(format!("unsupported geometry <{}>", other)),
    }
}

fn index_links(links: &[Link]) -> Result<HashMap<&str, LinkId>, String> {
    let mut ids = HashMap::new();
    for (id, link) in links.iter().enumerate() {
        if ids.insert(link.name.as_str(), id).is_some() {
            return Err(format!("duplicate link '{}'", link.name));
        }
    }
    Ok(ids)
}

fn parse_joints(robot: Node) -> Result<Vec<UnresolvedJoint>, String> {
    let joints: Vec<UnresolvedJoint> = elements(robot, "joint").map(parse_joint).collect::<Result<_, _>>()?;
    let mut names = HashSet::new();
    for unresolved in &joints {
        if !names.insert(unresolved.joint.name.as_str()) {
            return Err(format!("duplicate joint '{}'", unresolved.joint.name));
        }
    }
    Ok(joints)
}

fn parse_joint(node: Node) -> Result<UnresolvedJoint, String> {
    let name = node.attribute("name").ok_or("a <joint> has no name")?.to_string();
    let in_joint = |error: String| format!("joint '{}': {}", name, error);
    let type_text = node.attribute("type").ok_or_else(|| in_joint("no type".into()))?;
    let kind = JointKind::parse(type_text).ok_or_else(|| in_joint(format!("unsupported type '{}'", type_text)))?;
    let parent_name = linked_name(node, "parent").map_err(in_joint)?;
    let child_name = linked_name(node, "child").map_err(in_joint)?;
    let origin = parse_origin(node).map_err(in_joint)?;
    let axis = parse_axis(node, kind).map_err(in_joint)?;
    let limit = parse_limit(node, kind).map_err(in_joint)?;
    Ok(UnresolvedJoint {
        joint: Joint { name: name.clone(), kind, parent: 0, child: 0, origin, axis, limit },
        parent_name,
        child_name,
    })
}

fn linked_name(joint: Node, tag: &str) -> Result<String, String> {
    first_element(joint, tag)
        .and_then(|element| element.attribute("link"))
        .map(str::to_string)
        .ok_or_else(|| format!("no <{} link=\"...\">", tag))
}

fn parse_origin(node: Node) -> Result<Transform, String> {
    let Some(origin) = first_element(node, "origin") else { return Ok(Transform::IDENTITY) };
    let xyz = optional_vec3(origin, "xyz")?.unwrap_or(Vec3::ZERO);
    let rpy = optional_vec3(origin, "rpy")?.unwrap_or(Vec3::ZERO);
    Ok(Transform::from_xyz_rpy(xyz, rpy))
}

fn parse_axis(joint: Node, kind: JointKind) -> Result<Vec3, String> {
    let axis = match first_element(joint, "axis") {
        Some(axis) => optional_vec3(axis, "xyz")?.unwrap_or(Vec3::UNIT_X),
        None => Vec3::UNIT_X,
    };
    if kind.is_movable() && axis.normalized().is_none() {
        return Err("axis has zero length".into());
    }
    Ok(axis)
}

fn parse_limit(joint: Node, kind: JointKind) -> Result<Option<Limit>, String> {
    if !kind.requires_limit() {
        return Ok(None);
    }
    let limit = first_element(joint, "limit").ok_or("no <limit>")?;
    Ok(Some(Limit {
        lower: optional_scalar(limit, "lower")?.unwrap_or(0.0),
        upper: optional_scalar(limit, "upper")?.unwrap_or(0.0),
    }))
}

fn resolve_joints(unresolved: Vec<UnresolvedJoint>, link_ids: &HashMap<&str, LinkId>) -> Result<Vec<Joint>, String> {
    let resolve = |joint: &Joint, name: &str| {
        link_ids.get(name).copied().ok_or_else(|| format!("joint '{}': unknown link '{}'", joint.name, name))
    };
    unresolved
        .into_iter()
        .map(|UnresolvedJoint { mut joint, parent_name, child_name }| {
            joint.parent = resolve(&joint, &parent_name)?;
            joint.child = resolve(&joint, &child_name)?;
            if joint.parent == joint.child {
                return Err(format!("joint '{}': parent and child are the same link", joint.name));
            }
            Ok(joint)
        })
        .collect()
}

fn order_tree(links: &[Link], joints: Vec<Joint>) -> Result<(LinkId, Vec<Joint>), String> {
    let mut parent_joint: Vec<Option<usize>> = vec![None; links.len()];
    for (index, joint) in joints.iter().enumerate() {
        if parent_joint[joint.child].replace(index).is_some() {
            return Err(format!("link '{}' is the child of two joints", links[joint.child].name));
        }
    }
    let roots: Vec<LinkId> = (0..links.len()).filter(|&id| parent_joint[id].is_none()).collect();
    let root = match roots.as_slice() {
        [root] => *root,
        [] => return Err("robot has no root link".into()),
        many => {
            let names: Vec<&str> = many.iter().map(|&id| links[id].name.as_str()).collect();
            return Err(format!("robot has several root links: {}", names.join(", ")));
        }
    };

    let mut children_of: Vec<Vec<usize>> = vec![Vec::new(); links.len()];
    for (index, joint) in joints.iter().enumerate() {
        children_of[joint.parent].push(index);
    }
    let mut order = Vec::with_capacity(joints.len());
    let mut queue = VecDeque::from([root]);
    while let Some(link) = queue.pop_front() {
        for &index in &children_of[link] {
            order.push(index);
            queue.push_back(joints[index].child);
        }
    }
    if order.len() != joints.len() {
        return Err("some links are not reachable from the root".into());
    }

    let mut slots: Vec<Option<Joint>> = joints.into_iter().map(Some).collect();
    Ok((root, order.into_iter().filter_map(|index| slots[index].take()).collect()))
}

fn optional_vec3(node: Node, attribute: &str) -> Result<Option<Vec3>, String> {
    node.attribute(attribute).map(|text| parse_vec3(text).map_err(|error| format!("{}=\"{}\": {}", attribute, text, error))).transpose()
}

fn required_vec3(node: Node, attribute: &str) -> Result<Vec3, String> {
    optional_vec3(node, attribute)?.ok_or_else(|| format!("<{}> has no {}", node.tag_name().name(), attribute))
}

fn optional_scalar(node: Node, attribute: &str) -> Result<Option<f64>, String> {
    node.attribute(attribute)
        .map(|text| {
            parse_number(text.trim_matches(XML_WHITESPACE)).ok_or_else(|| format!("{}=\"{}\" is not a number", attribute, text))
        })
        .transpose()
}

fn required_scalar(node: Node, attribute: &str) -> Result<f64, String> {
    optional_scalar(node, attribute)?.ok_or_else(|| format!("<{}> has no {}", node.tag_name().name(), attribute))
}

pub fn parse_vec3(text: &str) -> Result<Vec3, String> {
    let tokens: Vec<&str> = text.split(XML_WHITESPACE).filter(|token| !token.is_empty()).collect();
    let [x, y, z] = tokens.as_slice() else {
        return Err(format!("expected 3 numbers, found {}", tokens.len()));
    };
    let number = |token: &str| parse_number(token).ok_or_else(|| format!("'{}' is not a number", token));
    Ok(Vec3::new(number(x)?, number(y)?, number(z)?))
}

pub fn parse_number(token: &str) -> Option<f64> {
    is_decimal_literal(token).then(|| token.parse::<f64>().ok()).flatten().filter(|value| value.is_finite())
}

fn is_decimal_literal(token: &str) -> bool {
    let all_digits = |text: &str| text.bytes().all(|byte| byte.is_ascii_digit());
    let unsigned = token.strip_prefix(['+', '-']).unwrap_or(token);
    let (mantissa, exponent) = match unsigned.split_once(['e', 'E']) {
        Some((mantissa, exponent)) => (mantissa, Some(exponent)),
        None => (unsigned, None),
    };
    let (whole, fraction) = match mantissa.split_once('.') {
        Some((whole, fraction)) => (whole, fraction),
        None => (mantissa, ""),
    };
    let mantissa_valid = all_digits(whole) && all_digits(fraction) && !(whole.is_empty() && fraction.is_empty());
    let exponent_valid = exponent.map_or(true, |exponent| {
        let digits = exponent.strip_prefix(['+', '-']).unwrap_or(exponent);
        !digits.is_empty() && all_digits(digits)
    });
    mantissa_valid && exponent_valid
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_every_legal_number_spelling() {
        let cases = [("1", 1.0), ("-0.5", -0.5), (".25", 0.25), ("3.", 3.0), ("+1", 1.0), ("1.5e-1", 0.15), ("-2E+0", -2.0), ("1e-400", 0.0), ("007", 7.0)];
        for (text, expected) in cases {
            assert_eq!(parse_number(text), Some(expected), "{text}");
        }
    }

    #[test]
    fn rejects_non_numbers() {
        for text in ["", ".", "+", "e5", "1e", "1e+", "two", "x", "1_000", "0,5", "1.2.3", "--1", "inf", "nan", "infinity", "0x10", "1e999", " 1", "1 "] {
            assert_eq!(parse_number(text), None, "{text:?}");
        }
    }

    #[test]
    fn vectors_need_exactly_three_numbers_split_by_xml_whitespace() {
        assert_eq!(parse_vec3(" \t1\r\n-2   .5 "), Ok(Vec3::new(1.0, -2.0, 0.5)));
        for text in ["1 2", "1 2 3 4", "", "0,0,1", "1 2 three", "1\u{a0}2 3"] {
            assert!(parse_vec3(text).is_err(), "{text:?}");
        }
    }
}
