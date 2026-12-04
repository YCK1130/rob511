use crate::collision::{Scene, Sphere};
use crate::configuration_space::{ConfigurationSpace, BASE_X, BASE_Y, BASE_YAW};
use crate::json::Json;
use crate::plane::Rectangle;
use crate::rrt_connect::State;
use crate::services::{number, number_list};
use crate::transform::Vec3;

pub fn scene(value: Option<&Json>) -> Result<Scene, String> {
    let scene = object(value, "'scene'")?;
    let boundary = object(scene.get("boundary"), "'scene.boundary'")?;
    let min = number_list(boundary.get("min"), 3, "'scene.boundary.min'")?;
    let max = number_list(boundary.get("max"), 3, "'scene.boundary.max'")?;
    let entries = scene.get("spheres").and_then(Json::as_array).ok_or("'scene.spheres' must be a list")?;
    let spheres = entries
        .iter()
        .enumerate()
        .map(|(index, entry)| {
            let what = format!("'scene.spheres[{}]'", index);
            let entry = object(Some(entry), &what)?;
            let center = number_list(entry.get("center"), 3, &format!("{} center", what))?;
            let radius = number(entry, "radius").map_err(|error| format!("{}: {}", what, error))?;
            Ok(Sphere { center: Vec3::new(center[0], center[1], center[2]), radius })
        })
        .collect::<Result<_, String>>()?;
    Ok(Scene { boundary: Rectangle { min: [min[0], min[1]], max: [max[0], max[1]] }, spheres })
}

pub fn names_base(value: Option<&Json>) -> bool {
    let names = value.and_then(|configuration| configuration.get("name")).and_then(Json::as_array);
    names.map_or(false, |names| names.iter().any(|name| matches!(name.as_str(), Some(BASE_X | BASE_Y | BASE_YAW))))
}

pub fn configuration(space: &ConfigurationSpace, value: Option<&Json>, what: &str) -> Result<State, String> {
    let malformed = || format!("{} must be an object with 'name' and 'position' lists", what);
    let configuration = value.filter(|value| matches!(value, Json::Object(_))).ok_or_else(malformed)?;
    let names = configuration.get("name").and_then(Json::as_array).ok_or_else(malformed)?;
    let positions = configuration.get("position").and_then(Json::as_array).ok_or_else(malformed)?;
    if names.len() != positions.len() {
        return Err(format!("{} has {} names but {} positions", what, names.len(), positions.len()));
    }
    let mut state = vec![0.0; space.coordinates.len()];
    for (name, position) in names.iter().zip(positions) {
        let Some(name) = name.as_str() else { continue };
        let Some(index) = space.coordinates.iter().position(|coordinate| coordinate.name == name) else { continue };
        state[index] = position.as_f64().filter(|value| value.is_finite()).ok_or_else(|| format!("{}: position of '{}' is not a number", what, name))?;
    }
    Ok(state)
}

fn object<'a>(value: Option<&'a Json>, what: &str) -> Result<&'a Json, String> {
    value.filter(|value| matches!(value, Json::Object(_))).ok_or_else(|| format!("{} must be an object", what))
}
