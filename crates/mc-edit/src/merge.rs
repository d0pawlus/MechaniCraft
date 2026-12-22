//! Joining two nodes of a [`Sketch`].

use crate::connector::Between;
use crate::gear::{Gear, Mesh};
use crate::sketch::{EditError, ForceBy, Sketch};
use crate::study::{Aim, Parameter};

impl Sketch {
    /// Whether a link, a gear pair or a connector joins two nodes, or one is
    /// guided or driven by a link that ends at the other. They have to stay
    /// apart.
    pub(crate) fn are_joined(&self, a: u32, b: u32) -> bool {
        let both = |nodes: &[u32]| nodes.contains(&a) && nodes.contains(&b);
        let wheels = |g: &Gear| g.wheels().iter().map(|w| w.node).collect::<Vec<_>>();
        let on_link = |node: u32, link: u32| {
            let ends = self.link(link).map(|l| l.nodes);
            ends.is_some_and(|[p, q]| both(&[node, p]) || both(&[node, q]))
        };
        self.links.iter().any(|l| both(&l.nodes))
            || self
                .tracks
                .iter()
                .any(|t| t.body.is_some_and(|link| on_link(t.node, link)))
            || self
                .gears
                .iter()
                .any(|g| matches!(g.mesh, Mesh::Rack { link } if on_link(g.wheel.node, link)))
            || self.gears.iter().any(|g| both(&wheels(g)))
            || self
                .connectors
                .iter()
                .any(|c| matches!(c.between, Between::Nodes(nodes) if both(&nodes)))
    }

    /// Joins node `from` with node `into`, which keeps its number and place.
    /// The joint has the supports, masses and loads of both.
    pub fn merge_nodes(&mut self, from: u32, into: u32) -> Result<(), EditError> {
        let old = *self.node(from).ok_or(EditError::UnknownNode(from))?;
        let to = self.node(into).ok_or(EditError::UnknownNode(into))?.pos();
        if from == into {
            return Ok(());
        }
        if self.are_joined(from, into) {
            return Err(EditError::NodesJoined(from, into));
        }
        // Turns the angles of the links along.
        self.move_node(from, to)?;
        self.nodes.retain(|n| n.nr != from);
        let node = self.node_mut(into)?;
        node.fix_x |= old.fix_x;
        node.fix_y |= old.fix_y;
        node.mass += old.mass;

        let rename = |nr: &mut u32| {
            if *nr == from {
                *nr = into;
            }
        };
        let rename_by = |by: &mut ForceBy| match by {
            ForceBy::NodeX(nr) | ForceBy::NodeY(nr) => rename(nr),
            ForceBy::Time => {}
        };
        self.links
            .iter_mut()
            .for_each(|l| l.nodes.iter_mut().for_each(rename));
        for gear in &mut self.gears {
            rename(&mut gear.wheel.node);
            if let Mesh::Gear { wheel, .. } | Mesh::Belt { wheel, .. } = &mut gear.mesh {
                rename(&mut wheel.node);
            }
        }
        self.tracks.iter_mut().for_each(|t| rename(&mut t.node));
        for force in &mut self.forces {
            rename(&mut force.node);
            rename_by(&mut force.by);
        }
        self.torques.iter_mut().for_each(|t| rename_by(&mut t.by));
        for connector in &mut self.connectors {
            if let Between::Nodes(nodes) = &mut connector.between {
                nodes.iter_mut().for_each(rename);
            }
        }
        let study = &mut self.study;
        // The range that was set for the remaining node wins.
        let kept: Vec<Parameter> = study.variables.iter().map(|v| v.of).collect();
        for v in &mut study.variables {
            match &mut v.of {
                Parameter::NodeX(nr) | Parameter::NodeY(nr) => rename(nr),
            }
        }
        let mut i = 0;
        study.variables.retain(|v| {
            i += 1;
            v.of == kept[i - 1] || !kept.contains(&v.of)
        });
        for goal in &mut study.goals {
            if let Aim::Path { node, .. } = &mut goal.aim {
                rename(node);
            }
        }
        Ok(())
    }
}
