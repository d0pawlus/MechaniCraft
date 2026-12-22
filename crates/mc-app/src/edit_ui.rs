//! Edit mode: tools, properties and the drawing area.

use std::hash::Hash;

use eframe::egui::{self, CursorIcon, DragValue, PointerButton, Sense, Stroke};
use mc_edit::{
    Between, DraftKind, EditError, Gravity, LinkShape, MergeKey, Mesh, Selection, Sketch, Snap,
    Status, Tool,
};
use mc_view::{BeltKind, Bounds, Camera, ViewTransform};

use crate::app::ViewerApp;
use crate::canvas::{self, Symbol, WheelMark, to_model, to_pos};

/// Distance at which the pointer hits nodes and links, in points.
const HIT_RADIUS: f64 = 10.0;
/// Circle around a joint with a rotary connector, in points.
const ROTARY_RADIUS: f32 = 9.0;
/// Smallest distance between grid lines, in points.
const GRID_PIXELS: f64 = 18.0;
/// Zoom per point of scrolling.
const SCROLL_ZOOM: f64 = 0.003;
/// Decimals shown for quantities in SI units and degrees.
const DECIMALS: usize = 9;
const EARTH_GRAVITY: Gravity = Gravity {
    value: 9.81,
    angle: -std::f64::consts::FRAC_PI_2,
};

const TOOLS: [(Tool, &str, &str); 8] = [
    (
        Tool::Select,
        "Select",
        "Click to select, drag a node to move it, drag empty space to move the view.",
    ),
    (
        Tool::Beam,
        "Beam",
        "Drag to draw a link of constant length. Ends join nodes they touch.",
    ),
    (
        Tool::Slider,
        "Slider",
        "Drag to draw a link of variable length. Ends join nodes they touch.",
    ),
    (
        Tool::Spring,
        "Spring",
        "Drag between two nodes, or from a node to a fixed point. Damper, friction, gas spring and sensor are in its properties.",
    ),
    (
        Tool::Gear,
        "Gear",
        "Drag between the centres of two gears, or from the centre of one to the link it rolls on. Belts are in its properties.",
    ),
    (
        Tool::Track,
        "Track",
        "Drag from a node in the direction it can move. The track can be bent, and fixed to a link.",
    ),
    (
        Tool::Support,
        "Support",
        "Click a node: fixed, rolling along x, rolling along y, free.",
    ),
    (
        Tool::Drive,
        "Drive",
        "Click a beam with a fixed end to turn it, or a slider to stretch it.",
    ),
];

impl ViewerApp {
    pub(crate) fn edit_controls(&mut self, ui: &mut egui::Ui) {
        if let Some(why) = &self.loads_skipped {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!("Loads of the .SAM file were not imported and will not be saved: {why}"),
            );
        }
        ui.horizontal_wrapped(|ui| {
            for (tool, name, hint) in TOOLS {
                let active = self.canvas.tool == tool;
                if ui
                    .selectable_label(active, name)
                    .on_hover_text(hint)
                    .clicked()
                {
                    self.canvas.cancel();
                    self.canvas.tool = tool;
                }
            }
        });
        if let Some((_, _, hint)) = TOOLS.iter().find(|t| t.0 == self.canvas.tool) {
            ui.weak(*hint);
        }
        ui.horizontal(|ui| {
            let undo = ui.add_enabled(self.editor.can_undo(), egui::Button::new("Undo"));
            if undo.clicked() {
                self.undo();
            }
            let redo = ui.add_enabled(self.editor.can_redo(), egui::Button::new("Redo"));
            if redo.clicked() {
                self.redo();
            }
            if ui.button("Fit view").clicked() {
                self.camera = None;
            }
        });
        ui.checkbox(&mut self.snap_to_grid, "Snap to grid");
        ui.separator();
        match self.canvas.selection(self.editor.sketch()) {
            Some(Selection::Node(nr)) => ui.push_id(("node", nr), |ui| self.node_panel(ui, nr)),
            Some(Selection::Link(nr)) => ui.push_id(("link", nr), |ui| self.link_panel(ui, nr)),
            Some(Selection::Connector(nr)) => {
                ui.push_id(("connector", nr), |ui| self.connector_panel(ui, nr))
            }
            Some(Selection::Gear(nr)) => ui.push_id(("gear", nr), |ui| self.gear_panel(ui, nr)),
            Some(Selection::Track(nr)) => ui.push_id(("track", nr), |ui| self.track_panel(ui, nr)),
            None => ui.push_id("project", |ui| self.project_panel(ui)),
        };
    }

    pub(crate) fn edit(&mut self, f: impl FnOnce(&mut Sketch) -> Result<(), EditError>) {
        let result = self.editor.apply(f);
        self.report(result);
    }

    /// Edit from a value that can be dragged: one undo step per drag.
    pub(crate) fn edit_value(
        &mut self,
        key: MergeKey,
        f: impl FnOnce(&mut Sketch) -> Result<(), EditError>,
    ) {
        let result = self.editor.apply_merged(key, f);
        self.report(result);
    }

    fn node_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let Some(node) = self.editor.sketch().node(nr).copied() else {
            return;
        };
        let speed = 1.0 / self.camera.map_or(1000.0, |c| c.scale);
        ui.strong(format!("Node {nr}"));
        if let Some(x) = number(ui, "x", node.x, speed, " m") {
            self.edit_value(("node x", nr), |s| s.move_node(nr, [x, node.y]));
        }
        if let Some(y) = number(ui, "y", node.y, speed, " m") {
            self.edit_value(("node y", nr), |s| s.move_node(nr, [node.x, y]));
        }
        let (mut fix_x, mut fix_y) = (node.fix_x, node.fix_y);
        let x = ui.checkbox(&mut fix_x, "Fixed in x").changed();
        let y = ui.checkbox(&mut fix_y, "Fixed in y").changed();
        if x || y {
            self.edit(|s| s.set_support(nr, fix_x, fix_y));
        }
        if let Some(mass) = number(ui, "Mass", node.mass, 0.01, " kg") {
            self.edit_value(("node mass", nr), |s| s.set_node_mass(nr, mass));
        }
        ui.separator();
        self.force_panel(ui, nr);
        let connectors = self.editor.sketch().connectors_of_node(nr);
        self.connector_list(ui, &connectors);
        let gears = self.editor.sketch().gears_of_node(nr);
        self.gear_list(ui, &gears);
        let tracks = self.editor.sketch().tracks_of_node(nr);
        self.track_list(ui, &tracks);
        self.delete_button(ui);
    }

    fn link_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let (Some(link), Some([p, q])) = (sketch.link(nr).copied(), sketch.link_ends(nr)) else {
            return;
        };
        let kind = match link.shape {
            LinkShape::Beam => "Beam",
            LinkShape::Slider => "Slider",
        };
        ui.strong(format!("{kind} {nr}"));
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let (length, angle) = (dx.hypot(dy), dy.atan2(dx));
        let moved = sketch.free_end(nr).map_or(0, |end| link.nodes[end]);
        let speed = 1.0 / self.camera.map_or(1000.0, |c| c.scale);
        let line = ui.scope(|ui| {
            let new = number(ui, "Length", length, speed, " m").filter(|&l| l > 0.0);
            let degrees = number(ui, "Angle", angle.to_degrees(), 0.5, "°");
            (new.is_some() || degrees.is_some()).then(|| {
                let angle = degrees.map_or(angle, f64::to_radians);
                (new.unwrap_or(length), angle)
            })
        });
        line.response.on_hover_text(format!("Moves node {moved}"));
        if let Some((length, angle)) = line.inner {
            self.edit_value(("link line", nr), |s| s.set_link_line(nr, length, angle));
        }
        if let Some(mass) = number(ui, "Mass", link.mass, 0.01, " kg") {
            self.edit_value(("link mass", nr), |s| s.edit_link(nr, |l| l.mass = mass));
        }
        // The force solver supports a slider's mass at its first node only.
        if link.shape == LinkShape::Beam
            && let Some(cog) = number(ui, "Centre of mass (0 to 1)", link.cog, 0.01, "")
        {
            self.edit_value(("link cog", nr), |s| s.edit_link(nr, |l| l.cog = cog));
        }
        if let Some(j) = number(ui, "Inertia", link.inertia, 0.001, " kg·m²") {
            self.edit_value(("link inertia", nr), |s| s.edit_link(nr, |l| l.inertia = j));
        }

        let mut held = self.editor.sketch().is_direction_fixed(nr);
        if ui.checkbox(&mut held, "Constant direction").changed() {
            self.edit(|s| s.set_direction_fixed(nr, held));
        }
        for (node, other) in self.editor.sketch().neighbours(nr) {
            let mut welded = self.editor.sketch().is_welded(nr, other);
            let text = format!("Rigid joint with link {other} (node {node})");
            if ui.checkbox(&mut welded, text).changed() {
                self.edit(|s| s.set_welded(nr, other, welded));
            }
        }
        ui.separator();
        let drive = self.editor.sketch().drive_of(nr);
        self.drive_panel(ui, drive, "Add drive", |s| s.add_drive(nr));
        ui.separator();
        self.torque_panel(ui, nr);
        self.rotary_panel(ui, nr);
        let racks = self.editor.sketch().racks_on_link(nr);
        self.gear_list(ui, &racks);
        let tracks = self.editor.sketch().tracks_on_link(nr);
        self.track_list(ui, &tracks);
        self.delete_button(ui);
    }

    fn project_panel(&mut self, ui: &mut egui::Ui) {
        let sketch = self.editor.sketch();
        ui.strong("Project");
        ui.label(format!(
            "{} nodes, {} links, {} drives",
            sketch.nodes.len(),
            sketch.links.len(),
            sketch.inputs.len()
        ));
        let gravity = sketch.gravity;
        let mut on = gravity.is_some();
        if ui.checkbox(&mut on, "Gravity").changed() {
            self.edit(|s| {
                s.gravity = on.then_some(EARTH_GRAVITY);
                Ok(())
            });
        }
        if let Some(g) = gravity.filter(|_| on) {
            if let Some(value) = number(ui, "Value", g.value, 0.01, " m/s²") {
                self.edit_value(("gravity", 0), |s| {
                    s.gravity = Some(Gravity { value, ..g });
                    Ok(())
                });
            }
            if let Some(deg) = number(ui, "Direction", g.angle.to_degrees(), 1.0, "°") {
                self.edit_value(("gravity", 1), |s| {
                    s.gravity = Some(Gravity {
                        angle: deg.to_radians(),
                        ..g
                    });
                    Ok(())
                });
            }
        }
        ui.weak("Select a node or a link to see its properties.");
    }

    pub(crate) fn delete_button(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        if ui.button("Delete").clicked() {
            self.delete_selected();
        }
    }

    // --- drawing area ------------------------------------------------------------

    pub(crate) fn edit_area(&mut self, ui: &mut egui::Ui) {
        let status = self.status().clone();
        egui::Panel::bottom("status").show(ui, |ui| {
            let color = match status {
                Status::Ready => ui.visuals().strong_text_color(),
                Status::Empty => ui.visuals().text_color(),
                _ => ui.visuals().warn_fg_color,
            };
            ui.colored_label(color, status.to_string());
        });
        egui::CentralPanel::no_frame().show(ui, |ui| self.drawing(ui));
    }

    fn drawing(&mut self, ui: &mut egui::Ui) {
        let drawing = self.begin_drawing(ui);
        self.pointer(ui, &drawing);
        let accent = ui.visuals().hyperlink_color;
        let (painter, pos) = (&drawing.painter, |p| drawing.to_pos(p));
        let sketch = self.editor.sketch();
        if let Some((kind, [a, b])) = self.canvas.draft(sketch) {
            let (a, b, color) = (pos(a), pos(b), accent.gamma_multiply(0.6));
            match kind {
                DraftKind::Link(shape) => {
                    painter.line_segment([a, b], Stroke::new(canvas::link_width(shape), color));
                }
                DraftKind::Spring => canvas::paint_connector(painter, a, b, Symbol::Spring, color),
                DraftKind::Gear | DraftKind::Track => {
                    painter.line_segment([a, b], Stroke::new(1.5, color));
                }
            }
        }
        let selected = self.canvas.selection(sketch);
        let color = ui.visuals().strong_text_color();
        paint_sketch(ui, painter, sketch, selected, color, pos);
        if let Some(p) = self.canvas.target(sketch) {
            painter.circle_stroke(pos(p), HIT_RADIUS as f32, Stroke::new(2.0, accent));
        }
    }

    /// Area with a grid that can be zoomed and moved.
    pub(crate) fn begin_drawing(&mut self, ui: &mut egui::Ui) -> Drawing {
        let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let rect = response.rect;
        #[cfg(test)]
        {
            self.drawing_rect = Some(rect);
        }
        let (origin, size) = canvas::area(rect);
        let mut camera = self.camera.unwrap_or_else(|| {
            let sketch = self.editor.sketch();
            let nodes = sketch.nodes.iter().map(|n| n.pos());
            let circles = sketch.gears.iter().flat_map(|g| sketch.gear_circles(g.nr));
            let tracks = sketch.tracks.iter().flat_map(|t| sketch.track_points(t.nr));
            let rims = circles.flat_map(|([x, y], r)| [[x - r, y - r], [x + r, y + r]]);
            Camera::fit(
                Bounds::around(nodes.chain(rims).chain(tracks)),
                size,
                2.0 * canvas::MARGIN,
            )
        });
        self.move_view(ui, &response, &mut camera);
        self.camera = Some(camera);
        let spacing = camera.grid_spacing(GRID_PIXELS);
        let transform = camera.transform(origin, size);
        let color = ui.visuals().weak_text_color();
        canvas::paint_grid(&painter, &transform, rect, spacing, color);
        Drawing {
            response,
            painter,
            transform,
            snap: Snap {
                radius: HIT_RADIUS / camera.scale,
                grid: self.snap_to_grid.then_some(spacing),
            },
        }
    }

    /// Zoom with the wheel or a pinch, move by dragging.
    pub(crate) fn move_view(
        &mut self,
        ui: &egui::Ui,
        response: &egui::Response,
        camera: &mut Camera,
    ) {
        let (origin, size) = canvas::area(response.rect);
        let secondary = response.dragged_by(PointerButton::Middle)
            || response.dragged_by(PointerButton::Secondary);
        if secondary || (self.panning && response.dragged()) {
            let d = response.drag_delta();
            camera.pan([f64::from(d.x), f64::from(d.y)]);
        }
        if let Some(pos) = response.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            let factor = (f64::from(scroll) * SCROLL_ZOOM).exp() * f64::from(pinch);
            if factor != 1.0 {
                camera.zoom(factor, to_model(&camera.transform(origin, size), pos));
            }
        }
    }

    /// Passes clicks and primary drags to the active tool.
    fn pointer(&mut self, ui: &egui::Ui, drawing: &Drawing) {
        let (response, snap) = (&drawing.response, drawing.snap);
        let model = |p| drawing.to_model(p);
        let button = PointerButton::Primary;
        if response.drag_started_by(button)
            // Where the button went down, not where the drag was recognised.
            && let Some(start) = ui.input(|i| i.pointer.press_origin())
        {
            self.panning = !self.canvas.press(&self.editor, model(start), snap);
        }
        if let Some(pos) = response.interact_pointer_pos().map(model) {
            if response.drag_stopped_by(button) {
                let result = self.canvas.release(&mut self.editor, pos, snap);
                self.report(result);
            } else if response.dragged_by(button) {
                self.canvas.drag(&mut self.editor, pos, snap);
            } else if response.clicked() {
                let result = self.canvas.click(&mut self.editor, pos, snap);
                self.report(result);
            }
        }
        if !response.dragged() {
            self.panning = false;
        }
        if response.hovered() {
            ui.ctx().set_cursor_icon(match self.canvas.tool {
                Tool::Select if self.panning => CursorIcon::Grabbing,
                Tool::Select => CursorIcon::Default,
                Tool::Beam | Tool::Slider | Tool::Spring | Tool::Gear | Tool::Track => {
                    CursorIcon::Crosshair
                }
                Tool::Support | Tool::Drive => CursorIcon::PointingHand,
            });
        }
    }
}

/// The area in which a mechanism is drawn.
pub(crate) struct Drawing {
    pub response: egui::Response,
    pub painter: egui::Painter,
    pub snap: Snap,
    transform: ViewTransform,
}

impl Drawing {
    pub fn to_pos(&self, p: [f64; 2]) -> egui::Pos2 {
        to_pos(&self.transform, p)
    }

    pub fn to_model(&self, p: egui::Pos2) -> [f64; 2] {
        to_model(&self.transform, p)
    }
}

/// Paints `sketch` with links and nodes in color `fg`.
pub(crate) fn paint_sketch(
    ui: &egui::Ui,
    painter: &egui::Painter,
    sketch: &Sketch,
    selected: Option<Selection>,
    fg: egui::Color32,
    pos: impl Fn([f64; 2]) -> egui::Pos2,
) {
    let visuals = ui.visuals();
    let (faint, accent) = (visuals.weak_text_color(), visuals.hyperlink_color);
    for track in &sketch.tracks {
        let active = selected == Some(Selection::Track(track.nr));
        let color = if active { accent } else { faint };
        let curve = sketch.track_curve(track.nr).into_iter();
        canvas::paint_track(painter, curve.map(&pos), color);
        if active {
            for p in sketch.track_points(track.nr) {
                let handle = egui::Rect::from_center_size(pos(p), egui::Vec2::splat(8.0));
                painter.rect_filled(handle, 1.0, accent);
            }
        }
    }
    for link in &sketch.links {
        let Some([a, b]) = sketch.link_ends(link.nr) else {
            continue;
        };
        let (a, b) = (pos(a), pos(b));
        let color = if selected == Some(Selection::Link(link.nr)) {
            accent
        } else {
            fg
        };
        painter.line_segment([a, b], Stroke::new(canvas::link_width(link.shape), color));
    }
    for c in &sketch.connectors {
        let color = if selected == Some(Selection::Connector(c.nr)) {
            accent
        } else {
            faint
        };
        match (c.between, sketch.connector_ends(c.nr)) {
            (_, Some([a, b])) => {
                canvas::paint_connector(painter, pos(a), pos(b), (&c.law).into(), color);
            }
            (Between::Angles(angles), None) => {
                if let Some(p) = joint_of(sketch, angles) {
                    painter.circle_stroke(pos(p), ROTARY_RADIUS, Stroke::new(2.0, color));
                }
            }
            _ => {}
        }
    }
    for gear in &sketch.gears {
        let color = if selected == Some(Selection::Gear(gear.nr)) {
            accent
        } else {
            faint
        };
        let circles = sketch.gear_circles(gear.nr).into_iter();
        let marks = circles.map(|(c, r)| WheelMark {
            center: pos(c),
            radius: pos([c[0] + r, c[1]]).x - pos(c).x,
            turned: 0.0,
        });
        let belt = match gear.mesh {
            Mesh::Belt { crossed: true, .. } => Some(BeltKind::Crossed),
            Mesh::Belt { .. } => Some(BeltKind::Open),
            Mesh::Gear { .. } | Mesh::Rack { .. } => None,
        };
        canvas::paint_gear(painter, &marks.collect::<Vec<_>>(), belt, color);
    }
    for input in &sketch.inputs {
        let positive = input.motion.iter().map(|s| s.travel).sum::<f64>() >= 0.0;
        if let Some([a, b]) = sketch.link_ends(input.element) {
            canvas::paint_length_drive(painter, pos(a), pos(b), positive, accent);
            continue;
        }
        let coupling = sketch.couplings.iter().find(|c| c.nr == input.element);
        if let Some(p) = coupling.and_then(|c| joint_of(sketch, c.angles)) {
            canvas::paint_rotary_drive(painter, pos(p), positive, accent);
        }
    }
    for node in &sketch.nodes {
        let c = pos(node.pos());
        canvas::paint_support(painter, (node.fix_x, node.fix_y), c, faint);
        let (fill, line) = if selected == Some(Selection::Node(node.nr)) {
            (accent, accent)
        } else {
            (visuals.panel_fill, fg)
        };
        canvas::paint_node(painter, c, fill, line);
    }
}

/// Position of the node at which two angles meet.
fn joint_of(sketch: &Sketch, angles: [u32; 2]) -> Option<[f64; 2]> {
    let on_link = sketch.links.iter().find_map(|l| {
        let end = l.angles.iter().position(|a| angles.contains(a))?;
        Some(l.nodes[end])
    });
    let mut wheels = sketch.gears.iter().flat_map(|g| g.wheels());
    let on_wheel = || wheels.find(|w| angles.contains(&w.angle)).map(|w| w.node);
    sketch.node(on_link.or_else(on_wheel)?).map(|n| n.pos())
}

/// Labelled number that can be dragged or typed; returns a changed value.
///
/// Typing takes effect when the field is left. Merely entering and leaving a
/// field does not change the value, although it shows fewer digits than stored.
pub(crate) fn number(
    ui: &mut egui::Ui,
    label: impl Into<String> + Hash,
    value: f64,
    speed: f64,
    suffix: &str,
) -> Option<f64> {
    let mut new = value;
    ui.horizontal(|ui| {
        let label = ui.label(label.into());
        ui.add(
            DragValue::new(&mut new)
                .speed(speed)
                .suffix(suffix)
                .update_while_editing(false)
                .custom_formatter(|v, _| decimal(v)),
        )
        .labelled_by(label.id);
    });
    (decimal(new) != decimal(value)).then_some(new)
}

/// Shortest decimal notation with at most [`DECIMALS`] decimals.
pub(crate) fn decimal(v: f64) -> String {
    let text = format!("{v:.DECIMALS$}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0" } else { text }.to_owned()
}

/// Shortest notation with at most five significant digits.
pub(crate) fn short(v: f64) -> String {
    let rounded = format!("{v:.4e}").parse().unwrap_or(v);
    if rounded == 0.0 || (1e-6..1e9).contains(&rounded.abs()) {
        rounded.to_string()
    } else {
        format!("{rounded:e}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimal_hides_noise_and_keeps_digits() {
        assert_eq!(decimal(0.1 + 0.2), "0.3");
        assert_eq!(decimal(0.0877582561890373), "0.087758256");
        assert_eq!(decimal(120.0), "120");
        assert_eq!(decimal(-1e-12), "0");
        assert_eq!(decimal(std::f64::consts::TAU.to_degrees()), "360");
    }

    #[test]
    fn short_keeps_five_digits() {
        for (v, text) in [
            (0.0, "0"),
            (0.123_456_7, "0.12346"),
            (-12_345.678, "-12346"),
            (1.0 / 3e9, "3.3333e-10"),
            (2.0, "2"),
            (1e-300, "1e-300"),
        ] {
            assert_eq!(short(v), text);
        }
    }
}
