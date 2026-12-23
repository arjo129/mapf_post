use core::panic;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use parry2d::bounding_volume::{BoundingVolume, Aabb};
use parry2d::na::{Isometry2, Point2};
use parry2d::query::cast_shapes_nonlinear;
use parry2d::query::{NonlinearRigidMotion, ShapeCastStatus};
use parry2d::shape::Shape;

pub use parry2d::na;
pub use parry2d::shape;
use petgraph::graph::DiGraph;

pub mod spatial_allocation;

#[cfg(test)]
mod sweep_line_tests;

/// A simple class to estimate a Robot's Semantic position based on its location
/// on a trajectory. It assumes you start near the start of the robot trajectory.
#[derive(Clone)]
pub struct WaypointFollower {
    trajectory: Trajectory,
    current_pose_on_trajectory: usize,
    agent_id: usize,
}

impl WaypointFollower {
    /// Construct the follower for `agent_id` based on a trajectory
    pub fn from_trajectory(agent_id: usize, trajectory: Trajectory) -> Self {
        Self {
            trajectory,
            current_pose_on_trajectory: 0,
            agent_id,
        }
    }

    /// Update position of waypoint follower by finding the closest point on the trajectory.
    ///
    /// This avoids getting stuck if a waypoint is missed, by projecting the robot's position
    /// onto the trajectory segments.
    pub fn update_position_estimate(&mut self, pose: &Isometry2<f32>, _uncertainty: f32) {
        if self.current_pose_on_trajectory >= self.trajectory.poses.len().saturating_sub(1) {
            return;
        }

        let robot_pos = Point2::from(pose.translation.vector);

        let mut closest_dist_sq = f32::MAX;
        let mut best_segment_start_idx = self.current_pose_on_trajectory;

        // Iterate from the current segment onwards to find the closest segment.
        // This prevents the follower from going backwards along the trajectory.
        for i in self.current_pose_on_trajectory..self.trajectory.poses.len().saturating_sub(1) {
            let p1 = Point2::from(self.trajectory.poses[i].translation.vector);
            let p2 = Point2::from(self.trajectory.poses[i + 1].translation.vector);
            let segment_vec = p2 - p1;
            let robot_to_p1 = robot_pos - p1;

            let t = if segment_vec.norm_squared() > 1e-6 {
                (robot_to_p1.dot(&segment_vec)) / segment_vec.norm_squared()
            } else {
                0.0 // Handle zero-length segments
            };

            let closest_point_on_segment = if t < 0.0 {
                p1
            } else if t > 1.0 {
                p2
            } else {
                p1 + t * segment_vec
            };

            let dist_sq = na::distance_squared(&robot_pos, &closest_point_on_segment);

            if dist_sq < closest_dist_sq {
                closest_dist_sq = dist_sq;

                // If the robot is at or past the end of the segment, it has passed this segment's start waypoint.
                if t >= 1.0 {
                    best_segment_start_idx = i + 1;
                } else {
                    best_segment_start_idx = i;
                }
            }
        }
        self.current_pose_on_trajectory = best_segment_start_idx;
    }

    /// Gives the next waypoint we should consider.
    pub fn next_waypoint(&self) -> Isometry2<f32> {
        if self.current_pose_on_trajectory + 1 >= self.trajectory.poses.len() {
            return *self.trajectory.poses.last().unwrap();
        }
        self.trajectory.poses[self.current_pose_on_trajectory + 1]
    }

    /// Returns a list of (x,y)  coordinates left for the robot to go through
    pub fn remaining_trajectory(&self) -> Vec<(f32, f32)> {
        let mut v = vec![];
        for p in self.current_pose_on_trajectory + 1..self.trajectory.poses.len() {
            v.push((
                self.trajectory.poses[p].translation.x,
                self.trajectory.poses[p].translation.y,
            ));
        }
        v
    }

    /// Returns the list of (x,y) coordinates that are currently safe for the robot to traverse
    pub fn remaining_safe_trajectory_segment(
        &self,
        seg: &CurrentlyAllocatedTrajSegment,
    ) -> Vec<(f32, f32)> {
        let mut v = vec![];
        for p in self.current_pose_on_trajectory + 1..seg.end_id {
            v.push((
                self.trajectory.poses[p].translation.x,
                self.trajectory.poses[p].translation.y,
            ));
        }
        v
    }

    /// Returns the current semantic waypoint
    pub fn get_semantic_waypoint(&mut self) -> SemanticWaypoint {
        SemanticWaypoint {
            agent: self.agent_id,
            trajectory_index: self.current_pose_on_trajectory,
        }
    }
}

#[cfg(test)]
#[test]
fn test_waypoint_follower() {
    use parry2d::na::Vector2;

    let example_trajectory = Trajectory {
        poses: vec![
            Isometry2::new(Vector2::new(0.0, 0.0), 0.0),
            Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
            Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
        ],
    };

    let mut follower = WaypointFollower::from_trajectory(0, example_trajectory.clone());
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[1].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 0);
    // Now lets move closer to the target but not reach it.
    follower.update_position_estimate(&Isometry2::new(Vector2::new(0.1, 0.0), 0.0), 0.1);

    // We should still be at the previous location
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[1].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 0);

    // Lets update our position to be close to the next waypoint, but not past it.
    follower.update_position_estimate(&Isometry2::new(Vector2::new(0.95, 0.0), 0.0), 0.1);
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[1].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 0);

    // Let's reach the next waypoint.
    follower.update_position_estimate(&Isometry2::new(Vector2::new(1.0, 0.0), 0.0), 0.1);
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[2].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 1);

    // Lets update our position to be close to the final pose.
    follower.update_position_estimate(&Isometry2::new(Vector2::new(1.95, 0.0), 0.0), 0.1);
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[2].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 1);

    // Let's reach the final pose
    follower.update_position_estimate(&Isometry2::new(Vector2::new(2.0, 0.0), 0.0), 0.1);
    let next_wp = follower.next_waypoint();
    assert!((next_wp.translation.x - example_trajectory.poses[2].translation.x).abs() < 0.01);
    let semantic_pose = follower.get_semantic_waypoint();
    assert_eq!(semantic_pose.trajectory_index, 2);
}

/// Semantic waypoint: A point on the trajectory that needs to be passed.
#[derive(Clone, Copy, Debug, Hash, PartialEq, Eq)]
pub struct SemanticWaypoint {
    pub agent: usize,
    pub trajectory_index: usize,
}

/// These are error codes for safe next state retrieval
#[derive(Clone, Copy, Debug, Hash, PartialEq, Eq)]
#[non_exhaustive]
pub enum SafeNextStatesError {
    /// An incorreect number of agents were added
    NumberOfAgentsNotMatching,
    /// The semantic state is incorrect. Probably the same agent is reporting state twice.
    InvalidSemanticState,
    /// Agent was not found. Probably a different agent was reporting stete at different times.
    AgentNotFound,
    /// Report a bug if this ever ever crops up
    InternalStateMisMatch,
}

/// Semantic Plan represents the plan in terms of SemanticWaypoints
#[derive(Clone, Debug, Default)]
pub struct SemanticPlan {
    /// Number of agents
    pub num_agents: usize,
    /// These serve as graph nodes, describing each waypoint
    pub waypoints: Vec<SemanticWaypoint>,
    /// For book keeping
    agent_time_to_wp_id: HashMap<SemanticWaypoint, usize>,
    /// Key comes after all of Values
    depends_on_all_of: HashMap<usize, Vec<usize>>,
    /// Next states. Key is the state
    potential_successors: HashMap<usize, Vec<usize>>,
}

impl SemanticPlan {
    /// Builds a [`SemanticPlan`] directly from per-agent trajectory lengths and
    /// explicit Type-2 dependencies `(blocked_waypoint, prerequisite_waypoint)`
    /// without running geometric collision detection.
    ///
    /// Type-1 sequential edges `(agent, i - 1) -> (agent, i)` are added
    /// automatically. Each `(blocked, prereq)` pair records that advancing past
    /// `blocked` requires `prereq.agent` to have moved past
    /// `prereq.trajectory_index` (matching `comes_before(&blocked)` containing
    /// `prereq`).
    pub fn from_dependencies(
        trajectory_lengths: &[usize],
        dependencies: &[(SemanticWaypoint, SemanticWaypoint)],
    ) -> Self {
        let mut plan = Self {
            num_agents: trajectory_lengths.len(),
            ..Default::default()
        };

        for (agent, &len) in trajectory_lengths.iter().enumerate() {
            for trajectory_index in 0..len {
                plan.add_waypoint(&SemanticWaypoint {
                    agent,
                    trajectory_index,
                });
                let wp_id = plan.waypoints.len() - 1;
                if trajectory_index == 0 {
                    plan.depends_on_all_of.insert(wp_id, Vec::new());
                } else {
                    plan.depends_on_all_of.insert(wp_id, vec![wp_id - 1]);
                    plan.potential_successors.insert(wp_id - 1, vec![wp_id]);
                }
            }
        }

        for &(blocked, prereq) in dependencies {
            let Some(&blocked_id) = plan.agent_time_to_wp_id.get(&blocked) else {
                continue;
            };
            let Some(&prereq_id) = plan.agent_time_to_wp_id.get(&prereq) else {
                continue;
            };
            let deps = plan.depends_on_all_of.entry(blocked_id).or_default();
            if !deps.contains(&prereq_id) {
                deps.push(prereq_id);
            }
            let succs = plan.potential_successors.entry(prereq_id).or_default();
            if !succs.contains(&blocked_id) {
                succs.push(blocked_id);
            }
        }

        plan
    }

    fn add_waypoint(&mut self, waypoint: &SemanticWaypoint) {
        self.agent_time_to_wp_id
            .insert(*waypoint, self.waypoints.len());
        self.waypoints.push(*waypoint);
    }

    fn last_time(&self) -> usize {
        self.waypoints
            .iter()
            .map(|wp| wp.trajectory_index)
            .max()
            .unwrap_or(0)
    }

    /// Use this to add an edge
    fn requires_comes_after(&mut self, after: &SemanticWaypoint, before: &SemanticWaypoint) {
        let Some(after_id) = self.agent_time_to_wp_id.get(before) else {
            return;
        };
        let Some(before_id) = self.agent_time_to_wp_id.get(after) else {
            return;
        };

        let Some(to_vals) = self.depends_on_all_of.get_mut(after_id) else {
            self.depends_on_all_of.insert(*after_id, vec![*before_id]);
            return;
        };
        if !to_vals.contains(before_id) {
            to_vals.push(*before_id);
        }

        let Some(to_vals) = self.potential_successors.get_mut(before_id) else {
            self.potential_successors
                .insert(*before_id, vec![*after_id]);
            return;
        };
        if !to_vals.contains(after_id) {
            to_vals.push(*after_id);
        }
    }

    /// Given a Semantic State Estimate, determine if its safe for the current agent to proceed
    /// The state estimate should consist of each agents semantic waypoint
    /// If there is a mismatch between the number of agents and number of
    pub fn is_safe_to_proceed(
        &self,
        current_state: &[SemanticWaypoint],
        agent: usize,
    ) -> Result<bool, SafeNextStatesError> {
        // Lots of O(n^2) behaviour that should really be O(n) or O(1) because our function signature takes current semantic state as a vec
        // TODO(arjo): add a new CurrentSemanticState struct. Require that it is a sorted vec or structure with correct
        if current_state.len() != self.num_agents {
            return Err(SafeNextStatesError::NumberOfAgentsNotMatching);
        }

        // Get the agents current waypoint
        let agent_curr_waypoint: Vec<_> =
            current_state.iter().filter(|x| x.agent == agent).collect();
        if agent_curr_waypoint.len() > 1 {
            return Err(SafeNextStatesError::InvalidSemanticState);
        }
        if agent_curr_waypoint.is_empty() {
            return Err(SafeNextStatesError::AgentNotFound);
        }

        // Try to get the next waypoint for the agent
        let Some(agent_next_waypoint) = self.get_next_for_agent(agent_curr_waypoint[0]) else {
            return Ok(false);
        };

        // Find out what dependencies the waypoint should come after
        let Some(waypoints_that_should_have_been_crossed) = self.comes_before(&agent_next_waypoint)
        else {
            return Err(SafeNextStatesError::InternalStateMisMatch);
        };

        let waypoints_that_should_have_been_crossed = waypoints_that_should_have_been_crossed
            .iter()
            .map(|wp_id| self.waypoints[*wp_id]);

        // Now for each waypoint find out if the other robot has crossed it
        let res = waypoints_that_should_have_been_crossed
            .filter(|wp| {
                let agent_to_check = wp.agent;
                let agent_curr_loc: Vec<_> = current_state
                    .iter()
                    .filter(|x| x.agent == agent_to_check)
                    .collect();
                if agent_to_check == agent {
                    return false;
                }
                if agent_curr_loc.len() > 1 {
                    panic!("malformed")
                }
                if agent_curr_loc.is_empty() {
                    panic!("Made-up agent")
                }
                if agent_curr_loc[0].trajectory_index <= wp.trajectory_index {
                    return true;
                }
                false
            })
            .count();

        Ok(res == 0)
    }

    fn get_next_for_agent(&self, waypoint: &SemanticWaypoint) -> Option<SemanticWaypoint> {
        let mut waypoint = *waypoint;
        waypoint.trajectory_index += 1;
        self.agent_time_to_wp_id
            .get(&waypoint)
            .map(|p| self.waypoints[*p])
    }

    /// Check which waypoints should come before the given waypoint
    pub fn comes_before(&self, waypoint: &SemanticWaypoint) -> Option<&Vec<usize>> {
        let Some(waypoint_id) = self.agent_time_to_wp_id.get(waypoint) else {
            return None;
        };

        self.depends_on_all_of.get(waypoint_id)
    }

    /// Returns a Pet-graph directed graph for further manipulation of the entire
    /// semantic plan
    pub fn to_petgraph(&self) -> DiGraph<SemanticWaypoint, ()> {
        let mut digraph = DiGraph::new();
        let mut node_index_map = HashMap::new();
        for waypoint in &self.waypoints {
            let node_index = digraph.add_node(*waypoint);
            node_index_map.insert(waypoint, node_index);
        }
        for (after, befores) in &self.depends_on_all_of {
            for before in befores {
                let Some(after) = self.waypoints.get(*after) else {
                    continue;
                };
                let Some(before) = self.waypoints.get(*before) else {
                    continue;
                };
                let Some(&after) = node_index_map.get(after) else {
                    continue;
                };
                let Some(&before) = node_index_map.get(before) else {
                    continue;
                };
                digraph.add_edge(before, after, ());
            }
        }
        digraph
    }

    /// Returns the traffic dependencies at the current time.
    pub fn get_current_cut(&self, current_state: &[SemanticWaypoint]) -> Self {
        let mut max_time_stamp = 0;

        // the minimum hashmap contains the lower time bound based on the
        let mut minimum = HashMap::new();
        for agent in current_state {
            max_time_stamp = agent.trajectory_index.max(max_time_stamp);
            minimum.insert(agent.agent, agent.trajectory_index);
        }

        let mut semantic_graph = Self::default();
        for waypoint in &self.waypoints {
            let Some(&minimum_wp) = minimum.get(&waypoint.agent) else {
                continue;
            };
            if waypoint.trajectory_index < minimum_wp {
                continue;
            }
            if waypoint.trajectory_index > max_time_stamp {
                continue;
            }
            semantic_graph.add_waypoint(waypoint);
        }
        for (after, befores) in &self.depends_on_all_of {
            for before in befores {
                let Some(after) = self.waypoints.get(*after) else {
                    continue;
                };
                let Some(before) = self.waypoints.get(*before) else {
                    continue;
                };

                if !semantic_graph.agent_time_to_wp_id.contains_key(after) {
                    continue;
                }

                if !semantic_graph.agent_time_to_wp_id.contains_key(before) {
                    continue;
                }

                semantic_graph.requires_comes_after(after, before);
            }
        }
        semantic_graph
    }

    /// Returns the traffic dependencies at the current time.
    pub fn current_traffic_deps(
        &self,
        current_state: &[SemanticWaypoint],
    ) -> DiGraph<SemanticWaypoint, ()> {
        let mut max_time_stamp = 0;
        let mut minimum = HashMap::new();
        for agent in current_state {
            max_time_stamp = agent.trajectory_index.max(max_time_stamp);
            minimum.insert(agent.agent, agent.trajectory_index);
        }

        let mut digraph = DiGraph::new();
        let mut node_index_map = HashMap::new();
        for waypoint in &self.waypoints {
            let Some(&minimum_wp) = minimum.get(&waypoint.agent) else {
                continue;
            };
            if waypoint.trajectory_index < minimum_wp {
                continue;
            }
            if waypoint.trajectory_index > max_time_stamp {
                continue;
            }
            let node_index = digraph.add_node(*waypoint);
            node_index_map.insert(waypoint, node_index);
        }
        for (after, befores) in &self.depends_on_all_of {
            for before in befores {
                let Some(after) = self.waypoints.get(*after) else {
                    continue;
                };
                let Some(before) = self.waypoints.get(*before) else {
                    continue;
                };
                let Some(&after) = node_index_map.get(after) else {
                    continue;
                };
                let Some(&before) = node_index_map.get(before) else {
                    continue;
                };
                digraph.add_edge(before, after, ());
            }
        }
        digraph
    }

    /// Generate a DOT representation of the graph for visualization
    /// Also colors the current state of the world.
    pub fn to_dot_with_results(&self, waypoints: &[SemanticWaypoint]) -> String {
        let mut dot = String::from("digraph SemanticPlan {\n");
        let mut color = "white";
        for (id, waypoint) in self.waypoints.iter().enumerate() {
            for wp in waypoints {
                if wp.agent == waypoint.agent {
                    if wp.trajectory_index < waypoint.trajectory_index {
                        color = "lightyellow";
                    } else if wp.trajectory_index == waypoint.trajectory_index {
                        color = "lightgreen";
                    }
                }
            }
            dot.push_str(&format!(
                "    {} [label=\"Agent: {}, Index: {}\", color = \"{}\"];\n",
                id, waypoint.agent, waypoint.trajectory_index, color
            ));
        }
        for (after, befores) in &self.depends_on_all_of {
            for before in befores {
                dot.push_str(&format!("    {} -> {};\n", before, after));
            }
        }
        dot.push_str("}\n");
        dot
    }
    /// Generate a DOT representation of the graph for visualization
    /// This is more for debugging than for actual use
    pub fn to_dot(&self) -> String {
        let mut dot = String::from("digraph SemanticPlan {\n");
        for (id, waypoint) in self.waypoints.iter().enumerate() {
            dot.push_str(&format!(
                "    {} [label=\"Agent: {}, Index: {}\"];\n",
                id, waypoint.agent, waypoint.trajectory_index
            ));
        }
        for (after, befores) in &self.depends_on_all_of {
            for before in befores {
                dot.push_str(&format!("    {} -> {};\n", before, after));
            }
        }
        dot.push_str("}\n");
        dot
    }

    /// Check if node participates in intersection.
    pub fn is_intersection_participant(
        &self,
        waypoint: &SemanticWaypoint,
    ) -> Option<IntersectionType> {
        let Some(wp_id) = self.agent_time_to_wp_id.get(waypoint) else {
            return None;
        };

        let Some(p) = self.depends_on_all_of.get(wp_id) else {
            return None;
        };

        let Some(q) = self.potential_successors.get(wp_id) else {
            return None;
        };
        if p.len() > 1 {
            let mut children = HashSet::new();
            for &wp in p {
                let wp = self.waypoints[wp];
                if wp.agent == waypoint.agent {
                    continue;
                }
                children.insert(wp);
            }
            return Some(IntersectionType::Next(children));
        }
        if q.len() > 1 {
            let mut children = HashSet::new();
            for &wp in q {
                let wp = self.waypoints[wp];
                if wp.agent == waypoint.agent {
                    continue;
                }
                children.insert(wp);
            }
            return Some(IntersectionType::Lead(children));
        }
        None
    }

    /// Returns if the waypoint is participating in a follower behaviour
    pub fn is_follower(&self, waypoint: &SemanticWaypoint) -> Vec<SemanticWaypoint> {
        if waypoint.trajectory_index + 1 > self.last_time() {
            // TODO(arjoc) We cant lead when weve reached the end. But we could
            // be a follower. We need to update the check in a way that supports this behaviour
            return vec![];
        }

        let mut next_waypoint = *waypoint;
        next_waypoint.trajectory_index += 1;

        let Some(wp_id) = self.agent_time_to_wp_id.get(waypoint) else {
            return vec![];
        };
        let Some(next_wp_id) = self.agent_time_to_wp_id.get(&next_waypoint) else {
            return vec![];
        };

        let Some(t_deps) = self.depends_on_all_of.get(wp_id) else {
            return vec![];
        };

        let Some(t_deps_next) = self.depends_on_all_of.get(next_wp_id) else {
            return vec![];
        };

        let mut depends_on = HashMap::new();
        for potential_follower in t_deps {
            if self.waypoints[*potential_follower].agent == waypoint.agent {
                continue;
            }

            let Some(followers) = depends_on.get_mut(&self.waypoints[*potential_follower].agent)
            else {
                depends_on.insert(
                    self.waypoints[*potential_follower].agent,
                    vec![self.waypoints[*potential_follower].trajectory_index],
                );
                continue;
            };

            followers.push(self.waypoints[*potential_follower].trajectory_index);
        }

        let mut next_depends_on = HashMap::new();
        for potential_follower in t_deps_next {
            if self.waypoints[*potential_follower].agent == waypoint.agent {
                continue;
            }

            let Some(followers) =
                next_depends_on.get_mut(&self.waypoints[*potential_follower].agent)
            else {
                next_depends_on.insert(
                    self.waypoints[*potential_follower].agent,
                    vec![self.waypoints[*potential_follower].trajectory_index],
                );
                continue;
            };
            followers.push(self.waypoints[*potential_follower].trajectory_index);
        }

        let mut followers = vec![];
        for (agent, times) in depends_on {
            let Some(prev_times) = next_depends_on.get(&agent) else {
                continue;
            };

            if times.iter().max() <= prev_times.clone().iter().max() {
                followers.push(SemanticWaypoint {
                    agent,
                    trajectory_index: *times.iter().max().unwrap(),
                });
            }
        }

        followers
    }

    pub fn get_claim_dict(
        &self,
        current_positions: &[SemanticWaypoint],
    ) -> HashMap<usize, CurrentlyAllocatedTrajSegment> {
        let mut allocate_till: HashMap<SemanticWaypoint, SemanticWaypoint> = HashMap::new();

        let mut agent_to_pos = HashMap::new();
        for &wp in current_positions {
            // Keep track of where other agents are
            agent_to_pos.insert(wp.agent, wp);
        }

        // Claim every waypoint that can be claimed.
        for wp in current_positions {
            let mut new_wp = *wp;
            loop {
                let prev_wp = new_wp;
                new_wp.trajectory_index += 1;
                if !self.agent_time_to_wp_id.contains_key(&new_wp) {
                    break;
                }
                let Some(deps) = self.comes_before(&prev_wp) else {
                    break;
                };
                let mut continue_to_mark = true;
                for dep in deps {
                    let dep_wp = self.waypoints[*dep];
                    let Some(other_agent) = agent_to_pos.get(&dep_wp.agent) else {
                        continue;
                    };

                    // HACK FOR TYPE I DEP
                    if other_agent.agent == wp.agent {
                        continue;
                    }

                    if other_agent.trajectory_index <= dep_wp.trajectory_index {
                        // stop blocking
                        continue_to_mark = false;
                    }
                }
                if !continue_to_mark {
                    break;
                }
            }
            allocate_till.insert(*wp, new_wp);
        }

        // Prepare output
        let mut final_reservation_table = HashMap::new();
        for (start, end) in allocate_till.iter() {
            final_reservation_table.insert(
                start.agent,
                CurrentlyAllocatedTrajSegment {
                    start_id: start.trajectory_index,
                    end_id: end.trajectory_index,
                },
            );
        }
        final_reservation_table
    }

    pub fn check_for_violation(&self, current_pos: &[SemanticWaypoint]) -> bool {
        let mut agent_to_pos = HashMap::new();
        for &wp in current_pos {
            agent_to_pos.insert(wp.agent, wp);
        }

        for wp in current_pos {
            if wp.trajectory_index == 0 {
                continue;
            }
            let prev_wp = SemanticWaypoint {
                agent: wp.agent,
                trajectory_index: wp.trajectory_index - 1,
            };
            if let Some(deps) = self.comes_before(&prev_wp) {
                for &dep_idx in deps {
                    let dep_wp = self.waypoints[dep_idx];

                    if dep_wp.agent == wp.agent {
                        continue;
                    }

                    if let Some(other_agent) = agent_to_pos.get(&dep_wp.agent)
                        && other_agent.trajectory_index <= dep_wp.trajectory_index
                    {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// The currently allocated trajectory segment based on the overall
/// progress of all other robots.
pub struct CurrentlyAllocatedTrajSegment {
    pub start_id: usize,
    pub end_id: usize,
}

/// Representation of the type of dependency. Is it a leader, a follower, an
/// intersection or in the vicinity.
pub enum AllocationStrategy {
    Leader(f32, f32), // Clears space till the end of the leader
    Follower(usize),  // Follows x
    IntersectionLead(usize),
    IntersectionWait(SemanticWaypoint),
    Vicinity,
}

#[derive(Debug, Clone)]
pub enum IntersectionType {
    Lead(HashSet<SemanticWaypoint>),
    Next(HashSet<SemanticWaypoint>),
}

/// Pose Trajectory
#[derive(Debug, Clone)]
pub struct Trajectory {
    pub poses: Vec<Isometry2<f32>>,
}

impl Trajectory {
    pub fn len(&self) -> usize {
        self.poses.len()
    }
}

/// Input of time discretized MAPF result
/// The trajectories are time discretized, and the
/// footprints are the shapes of the agents.
/// We expect all trajectories to be of the same length.
#[derive(Clone)]
pub struct MapfResult {
    /// The trajectories of the agents
    pub trajectories: Vec<Trajectory>,
    /// The shapes of the agents
    pub footprints: Vec<Arc<dyn Shape>>,
    /// The time discretization of the trajectories
    pub discretization_timestep: f32,
}

impl MapfResult {
    /// Create a snapshot of the MAPF result for a specific time window.
    pub fn slice(&self, start: usize, end: usize) -> Self {
        let actual_end = self
            .trajectories
            .iter()
            .map(|t| t.len())
            .min()
            .unwrap_or(0)
            .min(end);
        let actual_start = start.min(actual_end);

        let trajectories = self
            .trajectories
            .iter()
            .map(|t| Trajectory {
                poses: t.poses[actual_start..actual_end].to_vec(),
            })
            .collect();

        Self {
            trajectories,
            footprints: self.footprints.clone(),
            discretization_timestep: self.discretization_timestep,
        }
    }
}

impl std::fmt::Debug for MapfResult {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MapfResult")
            .field("trajectories", &self.trajectories)
            .field("discretization_timestep", &self.discretization_timestep)
            .finish()
    }
}

/// Sweep the objects to check their motion
fn calculate_nonlinear_rigid_motion(
    isometry1: &Isometry2<f32>,
    isometry2: &Isometry2<f32>,
    delta_time: f32,           // Time elapsed between the two isometries
    local_center: Point2<f32>, // Local center of rotation
) -> NonlinearRigidMotion {
    // 1. Calculate Linear Velocity:
    let linear_velocity =
        (isometry2.translation.vector - isometry1.translation.vector) / delta_time;

    // 2. Calculate Angular Velocity:
    //    This is more complex and involves extracting the rotation difference.
    let rotation1 = isometry1.rotation;
    let rotation2 = isometry2.rotation;

    // Calculate the relative rotation (rotation that transforms rotation1 to rotation2)
    let relative_rotation = rotation2 * rotation1.inverse();

    // Convert the relative rotation to an axis-angle representation
    let angle = relative_rotation.angle();

    // Angular velocity is the axis scaled by the angle and divided by the time step.
    let angular_velocity = angle / delta_time;

    NonlinearRigidMotion {
        start: *isometry1, // Or *isometry2, depending on your starting point
        local_center,
        linvel: linear_velocity,
        angvel: angular_velocity,
    }
}

/// Check if two static shapes overlap at the given poses.
fn shapes_overlap(
    pose_a: &Isometry2<f32>,
    shape_a: &dyn Shape,
    pose_b: &Isometry2<f32>,
    shape_b: &dyn Shape,
) -> bool {
    let aabb_a = shape_a.compute_aabb(pose_a);
    let aabb_b = shape_b.compute_aabb(pose_b);
    if !aabb_a.intersects(&aabb_b) {
        return false;
    }
    parry2d::query::intersection_test(pose_a, shape_a, pose_b, shape_b).unwrap_or(false)
}

/// Check if the robots collide while executing a motion.
fn collides(
    ti1: &Isometry2<f32>,
    ti2: &Isometry2<f32>,
    shape_i: &dyn Shape,
    tj1: &Isometry2<f32>,
    tj2: &Isometry2<f32>,
    shape_j: &dyn Shape,
    delta_time: f32,
) -> bool {
    let motion_i = calculate_nonlinear_rigid_motion(ti1, ti2, delta_time, Point2::origin());
    let motion_j = calculate_nonlinear_rigid_motion(tj1, tj2, delta_time, Point2::origin());
    let time_of_impact = cast_shapes_nonlinear(
        &motion_i, shape_i, &motion_j, shape_j, 0.0, delta_time, true,
    );
    if let Ok(Some(toi)) = time_of_impact {
        // Check if the time of impact is within the delta_time
        toi.time_of_impact <= delta_time
            || toi.status == ShapeCastStatus::PenetratingOrWithinTargetDist
    } else {
        false
    }
}

/// A Session manages the generation of semantic plans from MAPF results
/// by chunking trajectories and using a lookahead window for collision checking.
pub struct Session {
    mapf_result: MapfResult,
}

impl Session {
    pub fn new(mapf_result: MapfResult) -> Self {
        Self { mapf_result }
    }

    /// Generates a semantic plan for a specific window of time steps.
    ///
    /// `start_step`: The starting time step of the window.
    /// `lookahead`: How many steps ahead to look for collisions.
    pub fn plan_window(&self, start_step: usize, lookahead: usize) -> SemanticPlan {
        let snapshot = self.mapf_result.slice(start_step, start_step + lookahead);
        mapf_post(&snapshot)
    }
}

/// Simple implementation of mapf_post: A MapF -> semantic plan
/// Method.
/// TODO(arjoc): This can be improved.
///
/// Based on https://whoenig.github.io/publications/2019_RA-L_Hoenig.pdf
pub fn mapf_post(mapf_result: &MapfResult) -> SemanticPlan {
    let mut semantic_plan = SemanticPlan::default();
    semantic_plan.num_agents = mapf_result.trajectories.len();
    // Type 1 edges
    for agent in 0..mapf_result.trajectories.len() {
        for trajectory_index in 0..mapf_result.trajectories[agent].len() {
            semantic_plan.add_waypoint(&SemanticWaypoint {
                agent,
                trajectory_index,
            });

            if trajectory_index < 1 {
                semantic_plan
                    .depends_on_all_of
                    .insert(semantic_plan.waypoints.len() - 1, vec![]);
                continue;
            }
            semantic_plan.depends_on_all_of.insert(
                semantic_plan.waypoints.len() - 1,
                vec![semantic_plan.waypoints.len() - 2],
            );
            semantic_plan.potential_successors.insert(
                semantic_plan.waypoints.len() - 2,
                vec![semantic_plan.waypoints.len() - 1],
            );
        }
    }

    // Type 2 edges
    struct SegmentAabb {
        agent: usize,
        index: usize, // index in trajectory (represents motion from index-1 to index)
        aabb: Aabb,
    }

    let mut all_segments = Vec::new();
    let mut min_bound = Point2::new(f32::MAX, f32::MAX);
    let mut max_bound = Point2::new(f32::MIN, f32::MIN);

    for (agent_idx, trajectory) in mapf_result.trajectories.iter().enumerate() {
        let footprint = &*mapf_result.footprints[agent_idx];
        for i in 1..trajectory.len() {
            let aabb1 = footprint.compute_aabb(&trajectory.poses[i - 1]);
            let aabb2 = footprint.compute_aabb(&trajectory.poses[i]);
            let merged_aabb = aabb1.merged(&aabb2);
            
            min_bound.x = min_bound.x.min(merged_aabb.mins.x);
            min_bound.y = min_bound.y.min(merged_aabb.mins.y);
            max_bound.x = max_bound.x.max(merged_aabb.maxs.x);
            max_bound.y = max_bound.y.max(merged_aabb.maxs.y);

            all_segments.push(SegmentAabb {
                agent: agent_idx,
                index: i,
                aabb: merged_aabb,
            });
        }
    }

    let x_spread = max_bound.x - min_bound.x;
    let y_spread = max_bound.y - min_bound.y;
    let sort_by_x = x_spread >= y_spread;

    if sort_by_x {
        all_segments.sort_by(|a, b| a.aabb.mins.x.partial_cmp(&b.aabb.mins.x).unwrap());
    } else {
        all_segments.sort_by(|a, b| a.aabb.mins.y.partial_cmp(&b.aabb.mins.y).unwrap());
    }

    for i in 0..all_segments.len() {
        let seg1 = &all_segments[i];
        for j in i + 1..all_segments.len() {
            let seg2 = &all_segments[j];
            
            if sort_by_x {
                if seg2.aabb.mins.x > seg1.aabb.maxs.x {
                    break;
                }
            } else {
                if seg2.aabb.mins.y > seg1.aabb.maxs.y {
                    break;
                }
            }

            if seg1.agent == seg2.agent {
                continue;
            }

            // The original logic was:
            // if index1 < index2, agent2 depends on agent1.
            // Since we sorted by X or Y, seg1 and seg2 can be in any temporal order.
            let (earlier, later) = if seg1.index < seg2.index {
                (seg1, seg2)
            } else if seg2.index < seg1.index {
                (seg2, seg1)
            } else {
                // index1 == index2.
                continue;
            };

            // For now, let's just stick to the sweep-line and see if we can optimize it further.
            // Wait, the user said "Dont touch that part as things seem to be working fine".
            // So I should keep it close to original but optimize performance.

            if earlier.aabb.intersects(&later.aabb) {
                if collides(
                    &mapf_result.trajectories[earlier.agent].poses[earlier.index - 1],
                    &mapf_result.trajectories[earlier.agent].poses[earlier.index],
                    &*mapf_result.footprints[earlier.agent],
                    &mapf_result.trajectories[later.agent].poses[later.index - 1],
                    &mapf_result.trajectories[later.agent].poses[later.index],
                    &*mapf_result.footprints[later.agent],
                    mapf_result.discretization_timestep,
                ) {
                    semantic_plan.requires_comes_after(
                        &SemanticWaypoint {
                            agent: earlier.agent,
                            trajectory_index: earlier.index - 1,
                        },
                        &SemanticWaypoint {
                            agent: later.agent,
                            trajectory_index: later.index - 1,
                        },
                    );
                }
            }
        }
    }

    // Target-occupancy clearance check:
    // Ensure that before `agent_a` departs `poses[i]` into `poses[i + 1]`, any other `agent_b`
    // occupying a pose overlapping `poses[i + 1]` at `t <= i` has vacated that region.
    let num_agents = mapf_result.trajectories.len();
    for agent_a in 0..num_agents {
        let traj_a = &mapf_result.trajectories[agent_a].poses;
        let shape_a = &*mapf_result.footprints[agent_a];
        for i in 0..traj_a.len().saturating_sub(1) {
            let curr_pose = &traj_a[i];
            let next_pose = &traj_a[i + 1];
            for agent_b in 0..num_agents {
                if agent_a == agent_b {
                    continue;
                }
                let traj_b = &mapf_result.trajectories[agent_b].poses;
                if traj_b.len() < 2 {
                    continue;
                }
                let shape_b = &*mapf_result.footprints[agent_b];
                let max_t = i.min(traj_b.len() - 2);
                for t in 0..=max_t {
                    if !shapes_overlap(next_pose, shape_a, &traj_b[t], shape_b) {
                        continue;
                    }
                    if t == i {
                        if let Some(dep_next_pose) = traj_b.get(t + 1) {
                            if shapes_overlap(curr_pose, shape_a, dep_next_pose, shape_b) {
                                continue;
                            }
                        }
                    }
                    if let Some(clear_step) = ((t + 1)..traj_b.len())
                        .find(|&step| !shapes_overlap(next_pose, shape_a, &traj_b[step], shape_b))
                    {
                        semantic_plan.requires_comes_after(
                            &SemanticWaypoint {
                                agent: agent_b,
                                trajectory_index: clear_step - 1,
                            },
                            &SemanticWaypoint {
                                agent: agent_a,
                                trajectory_index: i,
                            },
                        );
                    }
                }
            }
        }
    }
    semantic_plan
}

// ---
// Unit Tests
// ---

#[cfg(test)]
mod tests {
    use parry2d::{na::Vector2, utils::hashset::HashSet};

    use super::*;
    use std::collections::HashMap; // Make sure HashMap is in scope

    #[test]
    fn test_add_waypoint() {
        let mut plan = SemanticPlan::default();
        let wp1 = SemanticWaypoint {
            agent: 0,
            trajectory_index: 0,
        };
        let wp2 = SemanticWaypoint {
            agent: 0,
            trajectory_index: 1,
        };
        let wp3 = SemanticWaypoint {
            agent: 1,
            trajectory_index: 0,
        };

        plan.add_waypoint(&wp1);
        assert_eq!(plan.waypoints.len(), 1);
        assert_eq!(plan.waypoints[0], wp1);
        assert_eq!(plan.agent_time_to_wp_id.get(&wp1), Some(&0));

        plan.add_waypoint(&wp2);
        assert_eq!(plan.waypoints.len(), 2);
        assert_eq!(plan.waypoints[1], wp2);
        assert_eq!(plan.agent_time_to_wp_id.get(&wp2), Some(&1));

        plan.add_waypoint(&wp3);
        assert_eq!(plan.waypoints.len(), 3);
        assert_eq!(plan.waypoints[2], wp3);
        assert_eq!(plan.agent_time_to_wp_id.get(&wp3), Some(&2));

        // Adding an existing waypoint (by value) should still add it again with a new ID
        // This behavior is derived from how `add_waypoint` is implemented.
        let wp1_again = SemanticWaypoint {
            agent: 0,
            trajectory_index: 0,
        };
        plan.add_waypoint(&wp1_again);
        assert_eq!(plan.waypoints.len(), 4);
        assert_eq!(plan.waypoints[3], wp1_again);
        assert_eq!(plan.agent_time_to_wp_id.get(&wp1_again), Some(&3)); // Now maps to the new ID
    }

    #[test]
    fn test_add_comes_after_basic() {
        let mut plan = SemanticPlan::default();
        let wp0_0 = SemanticWaypoint {
            agent: 0,
            trajectory_index: 0,
        }; // ID 0
        let wp0_1 = SemanticWaypoint {
            agent: 0,
            trajectory_index: 1,
        }; // ID 1
        let wp1_0 = SemanticWaypoint {
            agent: 1,
            trajectory_index: 0,
        }; // ID 2

        plan.add_waypoint(&wp0_0);
        plan.add_waypoint(&wp0_1);
        plan.add_waypoint(&wp1_0);

        // wp1_0 (ID 2) comes after wp0_0 (ID 0)
        plan.requires_comes_after(&wp0_0, &wp1_0);
        let mut expected_comes_after: HashMap<usize, Vec<usize>> = HashMap::new();
        expected_comes_after.insert(2, vec![0]);
        assert_eq!(plan.depends_on_all_of, expected_comes_after);

        // wp1_0 (ID 2) also comes after wp0_1 (ID 1)
        plan.requires_comes_after(&wp0_1, &wp1_0);
        let mut expected_comes_after_2: HashMap<usize, Vec<usize>> = HashMap::new();
        expected_comes_after_2.insert(2, vec![0, 1]);

        // Retrieve the actual vector and sort it for consistent comparison
        let mut actual_vec = plan.depends_on_all_of.get(&2).unwrap().clone();
        actual_vec.sort_unstable();

        // Retrieve the expected vector and sort it
        let mut expected_vec = expected_comes_after_2.get(&2).unwrap().clone();
        expected_vec.sort_unstable();

        assert_eq!(actual_vec, expected_vec);
    }

    #[test]
    fn test_add_comes_after_non_existent_waypoints() {
        let mut plan = SemanticPlan::default();
        let wp_a = SemanticWaypoint {
            agent: 0,
            trajectory_index: 0,
        };
        let wp_b = SemanticWaypoint {
            agent: 0,
            trajectory_index: 1,
        };
        let wp_c = SemanticWaypoint {
            agent: 0,
            trajectory_index: 2,
        };

        plan.add_waypoint(&wp_a); // ID 0

        // Attempt to add a dependency where 'before' waypoint (wp_b) is not in the plan
        plan.requires_comes_after(&wp_b, &wp_a);
        assert!(plan.depends_on_all_of.is_empty());

        // Attempt to add a dependency where 'after' waypoint (wp_c) is not in the plan
        plan.requires_comes_after(&wp_a, &wp_c);
        assert!(plan.depends_on_all_of.is_empty());

        // Add wp_c to the plan
        plan.add_waypoint(&wp_c); // ID 1

        // Now, this dependency should be added successfully: wp_c (ID 1) comes after wp_a (ID 0)
        plan.requires_comes_after(&wp_a, &wp_c);
        let mut expected_comes_after: HashMap<usize, Vec<usize>> = HashMap::new();
        expected_comes_after.insert(1, vec![0]);
        assert_eq!(plan.depends_on_all_of, expected_comes_after);
    }

    #[test]
    fn test_add_comes_after_self_dependency() {
        let mut plan = SemanticPlan::default();
        let wp1 = SemanticWaypoint {
            agent: 0,
            trajectory_index: 0,
        };

        plan.add_waypoint(&wp1); // ID 0

        // Test self-dependency: wp1 (ID 0) comes after wp1 (ID 0)
        plan.requires_comes_after(&wp1, &wp1);
        let mut expected_comes_after: HashMap<usize, Vec<usize>> = HashMap::new();
        expected_comes_after.insert(0, vec![0]);
        assert_eq!(plan.depends_on_all_of, expected_comes_after);
    }

    #[test]
    fn test_collision_detection() {
        let isometry1 = Isometry2::new(Vector2::new(0.0, 0.0), 0.0);
        let isometry2 = Isometry2::new(Vector2::new(1.0, 1.0), 0.0);
        let shape1 = Arc::new(parry2d::shape::Ball::new(0.5));
        let shape2 = Arc::new(parry2d::shape::Ball::new(0.5));
        let delta_time = 1.0;

        assert!(collides(
            &isometry1, &isometry2, &*shape1, &isometry1, &isometry2, &*shape2, delta_time
        ));
    }

    #[test]
    fn test_post_processing() {
        // Create a cross junction MapfResult
        let mapf_result = MapfResult {
            trajectories: vec![
                vec![
                    Isometry2::new(Vector2::new(0.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
                ], // Trajectory for agent1 (horizontal path)
                vec![
                    Isometry2::new(Vector2::new(1.0, -1.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, -1.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 1.0), 0.0),
                ], // Trajectory for agent2 (vertical path)
            ]
            .into_iter()
            .map(|poses| Trajectory { poses })
            .collect(),
            footprints: vec![
                Arc::new(parry2d::shape::Ball::new(0.49)), // Footprint for agent1
                Arc::new(parry2d::shape::Ball::new(0.49)), // Footprint for agent2
            ],
            discretization_timestep: 1.0, // Example timestep
        };

        // Generate the semantic plan
        let semantic_plan = mapf_post(&mapf_result);
        // Check the number of waypoints
        assert_eq!(semantic_plan.waypoints.len(), 8); // 4 for each agent
        let res = semantic_plan
            .comes_before(&SemanticWaypoint {
                agent: 1,
                trajectory_index: 2,
            })
            .unwrap();
        assert_eq!(res.len(), 3); // 3 waypoints should come before this one
        let t1 = semantic_plan.waypoints[res[0]];
        let t2 = semantic_plan.waypoints[res[1]];
        let t3 = semantic_plan.waypoints[res[2]];

        let desired = HashSet::from_iter(vec![t1, t2, t3]);
        assert!(desired.contains(&SemanticWaypoint {
            agent: 0,
            trajectory_index: 1
        }));
        assert!(desired.contains(&SemanticWaypoint {
            agent: 1,
            trajectory_index: 1
        }));
    }

    #[test]
    fn test_session_windowing() {
        use parry2d::shape::Ball;

        let footprint = Arc::new(Ball::new(0.5));
        let traj1 = Trajectory {
            poses: vec![
                Isometry2::new(Vector2::new(0.0, 0.0), 0.0),
                Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
                Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
            ],
        };
        let traj2 = Trajectory {
            poses: vec![
                Isometry2::new(Vector2::new(0.0, 1.0), 0.0),
                Isometry2::new(Vector2::new(0.0, 0.0), 0.0), // Collides with traj1 at t=1
                Isometry2::new(Vector2::new(0.0, -1.0), 0.0),
            ],
        };

        let mapf_result = MapfResult {
            trajectories: vec![traj1, traj2],
            footprints: vec![footprint.clone(), footprint],
            discretization_timestep: 1.0,
        };

        let session = Session::new(mapf_result.clone());

        // Full plan should find collision at t=1
        let full_plan = mapf_post(&mapf_result);
        assert!(full_plan.waypoints.len() > 0);

        // Window plan at t=0 with lookahead 2 (covers t=0, 1)
        let window_plan = session.plan_window(0, 2);
        assert_eq!(window_plan.waypoints.len(), 4); // 2 agents * 2 steps

        // Window plan at t=1 with lookahead 2 (covers t=1, 2)
        let window_plan2 = session.plan_window(1, 2);
        assert_eq!(window_plan2.waypoints.len(), 4);
    }

    #[test]
    fn test_is_intersection_participant_lead_and_next() {
        // Cross junction: agent 0 crosses (1, 0) at t=1; agent 1 crosses (1, 0) at t=2.
        let mapf_result = MapfResult {
            trajectories: vec![
                vec![
                    Isometry2::new(Vector2::new(0.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(2.0, 0.0), 0.0),
                ],
                vec![
                    Isometry2::new(Vector2::new(1.0, -1.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, -1.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 0.0), 0.0),
                    Isometry2::new(Vector2::new(1.0, 1.0), 0.0),
                ],
            ]
            .into_iter()
            .map(|poses| Trajectory { poses })
            .collect(),
            footprints: vec![
                Arc::new(parry2d::shape::Ball::new(0.49)),
                Arc::new(parry2d::shape::Ball::new(0.49)),
            ],
            discretization_timestep: 1.0,
        };

        let plan = mapf_post(&mapf_result);

        // Agent 0 at t=1 leads agent 1's crossing at t=2 (q contains agent 1's waypoint, not p).
        let a1 = SemanticWaypoint { agent: 0, trajectory_index: 1 };
        let b2 = SemanticWaypoint { agent: 1, trajectory_index: 2 };
        match plan.is_intersection_participant(&a1) {
            Some(IntersectionType::Lead(followers)) => {
                assert!(
                    followers.contains(&b2),
                    "Expected Lead followers to contain {:?}, got {:?}",
                    b2,
                    followers
                );
            }
            other => std::panic!("Expected IntersectionType::Lead, got {:?}", other),
        }

        // Agent 1 at t=2 depends on agent 0's crossing at t=1.
        match plan.is_intersection_participant(&b2) {
            Some(IntersectionType::Next(leaders)) => {
                assert!(
                    leaders.contains(&a1),
                    "Expected Next leaders to contain {:?}, got {:?}",
                    a1,
                    leaders
                );
            }
            other => std::panic!("Expected IntersectionType::Next, got {:?}", other),
        }
    }

    #[test]
    fn test_allocate_trajectory_revisiting_t_junction_no_panic() {
        use crate::spatial_allocation::{CurrentPosition, Grid2D};
        use parry2d::shape::Ball;

        // Two agents swap positions in a T-junction by backing into a stem and re-entering
        // the corridor in reverse order, revisiting shared cells multiple times.
        let footprint = Arc::new(Ball::new(0.45));
        let traj0 = Trajectory {
            poses: vec![
                Isometry2::new(Vector2::new(1.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(2.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(2.0, 1.0), 0.0), // enter siding
                Isometry2::new(Vector2::new(2.0, 1.0), 0.0), // wait in siding
                Isometry2::new(Vector2::new(2.0, 2.0), 0.0), // re-enter corridor
                Isometry2::new(Vector2::new(3.0, 2.0), 0.0),
            ],
        };
        let traj1 = Trajectory {
            poses: vec![
                Isometry2::new(Vector2::new(3.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(3.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(2.0, 2.0), 0.0), // pass junction
                Isometry2::new(Vector2::new(1.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(1.0, 2.0), 0.0),
                Isometry2::new(Vector2::new(1.0, 2.0), 0.0),
            ],
        };

        let mapf_result = MapfResult {
            trajectories: vec![traj0, traj1],
            footprints: vec![footprint.clone(), footprint],
            discretization_timestep: 1.0,
        };

        let grid = Grid2D::new(vec![vec![0i8; 20]; 20], 0.5);
        let positions = vec![
            CurrentPosition {
                semantic_position: SemanticWaypoint { agent: 0, trajectory_index: 0 },
                real_position: (1.0, 2.0),
            },
            CurrentPosition {
                semantic_position: SemanticWaypoint { agent: 1, trajectory_index: 0 },
                real_position: (3.0, 2.0),
            },
        ];

        let field = grid.allocate_trajectory(&mapf_result, &positions);
        assert!(field.get_alloc_for_agent(0).is_some());
        assert!(field.get_alloc_for_agent(1).is_some());
    }

    #[test]
    fn test_from_dependencies_matches_claim_dict_gating() {
        // Agent 0 has 3 waypoints (0..=2); Agent 1 has 3 waypoints (0..=2).
        // Agent 1 leaving wp 0 requires Agent 0 to have moved past wp 1 (i.e. reached wp 2).
        let plan = SemanticPlan::from_dependencies(
            &[3, 3],
            &[(
                SemanticWaypoint {
                    agent: 1,
                    trajectory_index: 0,
                },
                SemanticWaypoint {
                    agent: 0,
                    trajectory_index: 1,
                },
            )],
        );

        // Agent 0 at wp 0 -> Agent 1 is held at wp 0 (end_id == 1 means loop stopped at 0->1).
        let claims_blocked = plan.get_claim_dict(&[
            SemanticWaypoint {
                agent: 0,
                trajectory_index: 0,
            },
            SemanticWaypoint {
                agent: 1,
                trajectory_index: 0,
            },
        ]);
        assert_eq!(claims_blocked[&0].end_id, 3);
        assert_eq!(claims_blocked[&1].end_id, 1);

        // Agent 0 reaches wp 2 (> 1) -> Agent 1 is released all the way to the end.
        let claims_unblocked = plan.get_claim_dict(&[
            SemanticWaypoint {
                agent: 0,
                trajectory_index: 2,
            },
            SemanticWaypoint {
                agent: 1,
                trajectory_index: 0,
            },
        ]);
        assert_eq!(claims_unblocked[&1].end_id, 3);
    }
}
