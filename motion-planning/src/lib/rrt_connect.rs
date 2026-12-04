use crate::random::Xorshift;
use std::time::Instant;

pub type State = Vec<f64>;

pub trait Space {
    fn sample(&self, rng: &mut Xorshift) -> State;
    fn difference(&self, from: &[f64], to: &[f64]) -> State;
    fn motion_valid(&self, from: &[f64], to: &[f64]) -> bool;

    fn distance(&self, from: &[f64], to: &[f64]) -> f64 {
        norm(&self.difference(from, to))
    }
}

pub struct Budget {
    pub max_iterations: u64,
    pub step_size: f64,
    pub deadline: Instant,
}

#[derive(Debug, Clone)]
pub struct Vertex {
    pub state: State,
    pub parent: Option<usize>,
    pub added: usize,
}

#[derive(Debug, Clone, Default)]
pub struct Tree {
    pub vertices: Vec<Vertex>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Outcome {
    Found(Vec<State>),
    NoPath(String),
}

pub struct Search {
    pub start_tree: Tree,
    pub goal_tree: Tree,
    pub iterations: u64,
    pub outcome: Outcome,
}

enum Extension {
    Reached(usize),
    Advanced(usize),
    Trapped,
}

struct Growth<'a, S: Space> {
    space: &'a S,
    step_size: f64,
    added: usize,
}

impl Tree {
    fn rooted(state: State, added: usize) -> Tree {
        Tree { vertices: vec![Vertex { state, parent: None, added }] }
    }

    fn nearest<S: Space>(&self, space: &S, target: &[f64]) -> usize {
        let distances = self.vertices.iter().map(|vertex| space.distance(&vertex.state, target));
        distances.enumerate().fold((0, f64::INFINITY), |best, (index, distance)| if distance < best.1 { (index, distance) } else { best }).0
    }

    fn path_from_root(&self, mut index: usize) -> Vec<State> {
        let mut path = vec![self.vertices[index].state.clone()];
        while let Some(parent) = self.vertices[index].parent {
            path.push(self.vertices[parent].state.clone());
            index = parent;
        }
        path.reverse();
        path
    }
}

impl<'a, S: Space> Growth<'a, S> {
    fn extend(&mut self, tree: &mut Tree, target: &[f64]) -> Extension {
        let near = tree.nearest(self.space, target);
        let from = &tree.vertices[near].state;
        let delta = self.space.difference(from, target);
        let length = norm(&delta);
        let reaches = length <= self.step_size;
        let state: State = if reaches {
            target.to_vec()
        } else {
            from.iter().zip(&delta).map(|(value, change)| value + change * self.step_size / length).collect()
        };
        if !self.space.motion_valid(from, &state) {
            return Extension::Trapped;
        }
        self.added += 1;
        tree.vertices.push(Vertex { state, parent: Some(near), added: self.added });
        let index = tree.vertices.len() - 1;
        if reaches {
            Extension::Reached(index)
        } else {
            Extension::Advanced(index)
        }
    }

    fn connect(&mut self, tree: &mut Tree, target: &[f64]) -> Option<usize> {
        loop {
            match self.extend(tree, target) {
                Extension::Reached(index) => return Some(index),
                Extension::Advanced(_) => continue,
                Extension::Trapped => return None,
            }
        }
    }
}

pub fn rrt_connect<S: Space>(space: &S, start: &[f64], goal: &[f64], budget: &Budget, rng: &mut Xorshift) -> Search {
    let mut search = Search {
        start_tree: Tree::rooted(start.to_vec(), 0),
        goal_tree: Tree::rooted(goal.to_vec(), 0),
        iterations: 0,
        outcome: Outcome::NoPath(format!("no path found within {} iterations", budget.max_iterations)),
    };
    if space.motion_valid(start, goal) {
        search.outcome = Outcome::Found(vec![start.to_vec(), goal.to_vec()]);
        return search;
    }
    let mut growth = Growth { space, step_size: budget.step_size, added: 0 };
    let mut start_is_a = true;
    while search.iterations < budget.max_iterations {
        if Instant::now() >= budget.deadline {
            search.outcome = Outcome::NoPath(format!("no path found before the time limit ({} iterations)", search.iterations));
            break;
        }
        search.iterations += 1;
        let sample = space.sample(rng);
        let (tree_a, tree_b) = if start_is_a { (&mut search.start_tree, &mut search.goal_tree) } else { (&mut search.goal_tree, &mut search.start_tree) };
        let new_vertex = match growth.extend(tree_a, &sample) {
            Extension::Reached(index) | Extension::Advanced(index) => Some(index),
            Extension::Trapped => None,
        };
        if let Some(index_a) = new_vertex {
            let joint_state = tree_a.vertices[index_a].state.clone();
            if let Some(index_b) = growth.connect(tree_b, &joint_state) {
                let (start_index, goal_index) = if start_is_a { (index_a, index_b) } else { (index_b, index_a) };
                search.outcome = Outcome::Found(joined_path(&search.start_tree, start_index, &search.goal_tree, goal_index));
                return search;
            }
        }
        start_is_a = !start_is_a;
    }
    search
}

fn joined_path(start_tree: &Tree, start_index: usize, goal_tree: &Tree, goal_index: usize) -> Vec<State> {
    let mut path = start_tree.path_from_root(start_index);
    let mut back_half = goal_tree.path_from_root(goal_index);
    back_half.reverse();
    path.extend(back_half.into_iter().skip(1));
    path
}

pub fn norm(values: &[f64]) -> f64 {
    values.iter().map(|value| value * value).sum::<f64>().sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    struct Corridor;

    impl Space for Corridor {
        fn sample(&self, rng: &mut Xorshift) -> State {
            vec![rng.uniform(0.0, 10.0), rng.uniform(0.0, 10.0)]
        }

        fn difference(&self, from: &[f64], to: &[f64]) -> State {
            vec![to[0] - from[0], to[1] - from[1]]
        }

        fn motion_valid(&self, from: &[f64], to: &[f64]) -> bool {
            let crosses_wall = (from[0] - 5.0) * (to[0] - 5.0) <= 0.0;
            let gap = |p: &[f64]| (4.0..=6.0).contains(&p[1]);
            !crosses_wall || (gap(from) && gap(to))
        }
    }

    fn budget(max_iterations: u64) -> Budget {
        Budget { max_iterations, step_size: 0.5, deadline: Instant::now() + Duration::from_secs(10) }
    }

    #[test]
    fn finds_a_path_through_the_gap_with_exact_endpoints() {
        let search = rrt_connect(&Corridor, &[1.0, 1.0], &[9.0, 9.0], &budget(5000), &mut Xorshift::seeded(3));
        let Outcome::Found(path) = search.outcome else { panic!("no path") };
        assert_eq!(path.first().unwrap(), &vec![1.0, 1.0]);
        assert_eq!(path.last().unwrap(), &vec![9.0, 9.0]);
        assert!(path.windows(2).all(|pair| Corridor.motion_valid(&pair[0], &pair[1])));
    }

    #[test]
    fn reports_no_path_after_the_budget() {
        struct Sealed;
        impl Space for Sealed {
            fn sample(&self, rng: &mut Xorshift) -> State {
                Corridor.sample(rng)
            }
            fn difference(&self, from: &[f64], to: &[f64]) -> State {
                Corridor.difference(from, to)
            }
            fn motion_valid(&self, from: &[f64], to: &[f64]) -> bool {
                (from[0] - 5.0) * (to[0] - 5.0) > 0.0
            }
        }
        let search = rrt_connect(&Sealed, &[1.0, 1.0], &[9.0, 9.0], &budget(300), &mut Xorshift::seeded(3));
        assert!(matches!(search.outcome, Outcome::NoPath(_)));
        assert_eq!(search.iterations, 300);
    }
}
