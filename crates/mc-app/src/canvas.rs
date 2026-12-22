//! Painting mechanisms: shared by the animation and the editor.

use eframe::egui::{self, Color32, Painter, Pos2, Rect, Shape, Stroke, Vec2};
use mc_edit::LinkShape;
use mc_view::{BeltKind, Document, LinkKind, ViewTransform};

use crate::app::Curves;

/// Empty border around the mechanism, in points.
pub const MARGIN: f64 = 32.0;
const LINK_WIDTH: f32 = 4.0;
const SLIDER_WIDTH: f32 = 8.0;
const NODE_RADIUS: f32 = 4.0;
const SUPPORT_SIZE: f32 = 10.0;
const PATH_WIDTH: f32 = 1.5;
const TRACK_WIDTH: f32 = 3.0;
const DRIVE_RADIUS: f32 = 14.0;
/// Grid lines beyond this number would only fill the area.
const MAX_GRID_LINES: f64 = 500.0;

/// Width of a link line.
pub fn link_width(shape: LinkShape) -> f32 {
    match shape {
        LinkShape::Beam => LINK_WIDTH,
        LinkShape::Slider => SLIDER_WIDTH,
    }
}

/// Screen position of model point `p`.
pub fn to_pos(vt: &ViewTransform, p: [f64; 2]) -> Pos2 {
    let s = vt.to_screen(p);
    // Screen coordinates fit comfortably in f32.
    Pos2::new(s[0] as f32, s[1] as f32)
}

/// Screen length of model length `l`.
pub fn length_on_screen(vt: &ViewTransform, l: f64) -> f32 {
    to_pos(vt, [l, 0.0]).x - to_pos(vt, [0.0, 0.0]).x
}

/// Model point at screen position `p`.
pub fn to_model(vt: &ViewTransform, p: Pos2) -> [f64; 2] {
    vt.to_model([f64::from(p.x), f64::from(p.y)])
}

/// How a connector is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Symbol {
    Spring,
    GasSpring,
    Damper,
    Friction,
    Sensor,
}

impl From<&mc_edit::ConnectorLaw> for Symbol {
    fn from(law: &mc_edit::ConnectorLaw) -> Self {
        use mc_edit::ConnectorLaw as L;
        match law {
            L::Sensor => Self::Sensor,
            L::Spring { .. } | L::SpringCurve(_) => Self::Spring,
            L::GasSpring { .. } => Self::GasSpring,
            L::Damper { .. } => Self::Damper,
            L::Friction { .. } => Self::Friction,
        }
    }
}

impl From<&mc_kineto::ConnectorLaw> for Symbol {
    fn from(law: &mc_kineto::ConnectorLaw) -> Self {
        use mc_kineto::ConnectorLaw as L;
        match law {
            L::Sensor => Self::Sensor,
            L::Spring { .. } | L::SpringCurve(_) => Self::Spring,
            L::GasSpring { .. } => Self::GasSpring,
            L::Damper { .. } => Self::Damper,
            L::Friction { .. } => Self::Friction,
        }
    }
}

/// Symbol of a connector on the line from `a` to `b`.
pub fn paint_connector(painter: &Painter, a: Pos2, b: Pos2, symbol: Symbol, color: Color32) {
    const HALF: f32 = 14.0;
    const SIDE: f32 = 6.0;
    let stroke = Stroke::new(1.5, color);
    let length = (b - a).length();
    let dir = if length > 0.0 {
        (b - a) / length
    } else {
        Vec2::X
    };
    // Along the line from its middle, and to the side.
    let at = |x: f32, y: f32| a + 0.5 * (b - a) + x * dir + y * dir.rot90();
    let half = HALF.min(0.4 * length);
    let line = |points: Vec<Pos2>| painter.add(Shape::line(points, stroke));
    match symbol {
        Symbol::Sensor => {
            painter.extend(Shape::dashed_line(&[a, b], stroke, 6.0, 4.0));
            return;
        }
        Symbol::Spring => {
            const TURNS: u8 = 8;
            let mut points = vec![a, at(-half, 0.0)];
            for i in 0..TURNS {
                let x = half * (2.0 * (f32::from(i) + 0.5) / f32::from(TURNS) - 1.0);
                points.push(at(x, if i % 2 == 0 { SIDE } else { -SIDE }));
            }
            points.extend([at(half, 0.0), b]);
            line(points);
            return;
        }
        Symbol::GasSpring => {
            line(vec![
                at(-half, SIDE),
                at(half, SIDE),
                at(half, -SIDE),
                at(-half, -SIDE),
                at(-half, SIDE),
            ]);
        }
        Symbol::Damper => {
            line(vec![
                at(half, SIDE),
                at(-half, SIDE),
                at(-half, -SIDE),
                at(half, -SIDE),
            ]);
        }
        Symbol::Friction => {
            line(vec![at(-half, SIDE), at(half, SIDE)]);
            line(vec![at(-half, -SIDE), at(half, -SIDE)]);
        }
    }
    // Piston rod or friction pad.
    line(vec![a, at(-half, 0.0)]);
    line(vec![at(0.0, SIDE), at(0.0, -SIDE)]);
    line(vec![at(0.0, 0.0), b]);
}

/// Curve that guides a node.
pub fn paint_track(painter: &Painter, curve: impl Iterator<Item = Pos2>, color: Color32) {
    painter.line(curve.collect(), Stroke::new(TRACK_WIDTH, color));
}

/// A wheel on the screen.
#[derive(Debug, Clone, Copy)]
pub struct WheelMark {
    pub center: Pos2,
    pub radius: f32,
    /// Counter-clockwise rotation, shown by a spoke.
    pub turned: f32,
}

/// Wheels of a gear, joined by a belt if there is one.
pub fn paint_gear(painter: &Painter, wheels: &[WheelMark], belt: Option<BeltKind>, color: Color32) {
    let stroke = Stroke::new(1.5, color);
    for w in wheels {
        painter.circle_stroke(w.center, w.radius, stroke);
        // The screen y axis points down.
        let spoke = w.radius * Vec2::angled(-w.turned);
        painter.line_segment([w.center, w.center + spoke], stroke);
    }
    if let (&[a, b], Some(kind)) = (wheels, belt) {
        for ends in belt_lines(a, b, kind) {
            painter.line_segment(ends, stroke);
        }
    }
}

/// Straight parts of a belt: common tangents of two circles; none when one
/// circle lies within or, for a crossed belt, overlaps the other.
fn belt_lines(a: WheelMark, b: WheelMark, kind: BeltKind) -> Vec<[Pos2; 2]> {
    let d = b.center - a.center;
    // Which side of the second wheel the belt touches.
    let r2 = match kind {
        BeltKind::Open => b.radius,
        BeltKind::Crossed => -b.radius,
    };
    let cos = (a.radius - r2) / d.length();
    if !cos.is_finite() || cos.abs() >= 1.0 {
        return Vec::new();
    }
    let sin = (1.0 - cos * cos).sqrt();
    let u = d.normalized();
    [sin, -sin]
        .map(|s| {
            let n = cos * u + s * u.rot90();
            [a.center + a.radius * n, b.center + r2 * n]
        })
        .to_vec()
}

/// Origin and size of `rect` for a [`ViewTransform`].
pub fn area(rect: Rect) -> ([f64; 2], [f64; 2]) {
    (
        [f64::from(rect.min.x), f64::from(rect.min.y)],
        [f64::from(rect.width()), f64::from(rect.height())],
    )
}

/// Paints `doc` in `frame`, with the path of `path_node`.
pub fn paint(
    ui: &egui::Ui,
    painter: &Painter,
    vt: &ViewTransform,
    doc: &Document,
    frame: usize,
    path_node: Option<u32>,
) {
    let visuals = ui.visuals();
    let fg = visuals.strong_text_color();
    let accent = visuals.selection.bg_fill;

    if let Some(nr) = path_node {
        paint_curve(
            painter,
            vt,
            &doc.node_path(nr),
            Stroke::new(PATH_WIDTH, accent),
        );
    }
    for seg in doc.link_segments(frame) {
        let shape = match seg.kind {
            LinkKind::Beam => LinkShape::Beam,
            LinkKind::Slider => LinkShape::Slider,
        };
        painter.line_segment(
            [to_pos(vt, seg.p), to_pos(vt, seg.q)],
            Stroke::new(link_width(shape), fg),
        );
    }
    for (connector, [a, b]) in doc.connector_ends(frame) {
        let symbol = Symbol::from(&connector.law);
        paint_connector(painter, to_pos(vt, a), to_pos(vt, b), symbol, accent);
    }
    for curve in doc.tracks(frame) {
        paint_track(painter, curve.into_iter().map(|p| to_pos(vt, p)), accent);
    }
    for gear in doc.gears(frame) {
        let marks = gear.wheels.iter().map(|w| WheelMark {
            center: to_pos(vt, w.center),
            radius: length_on_screen(vt, w.radius),
            // A whole turn looks the same.
            turned: (w.turned % std::f64::consts::TAU) as f32,
        });
        paint_gear(painter, &marks.collect::<Vec<_>>(), gear.belt, accent);
    }
    for node in &doc.scene.nodes {
        let Some(p) = doc.node_position(frame, node.nr) else {
            continue;
        };
        let center = to_pos(vt, p);
        let fixed = (node.fixed_x, node.fixed_y);
        paint_support(painter, fixed, center, visuals.weak_text_color());
        paint_node(painter, center, visuals.panel_fill, fg);
    }
}

fn paint_curve(painter: &Painter, vt: &ViewTransform, points: &[[f64; 2]], stroke: Stroke) {
    let points = points.iter().map(|&p| to_pos(vt, p)).collect();
    painter.add(Shape::line(points, stroke));
}

/// Paints the curves chosen in `curves` for `frame`.
pub fn paint_curves(
    ui: &egui::Ui,
    painter: &Painter,
    vt: &ViewTransform,
    doc: &Document,
    frame: usize,
    path_node: Option<u32>,
    curves: Curves,
) {
    let [velocity, evolute, fixed, moving] = curve_colors(ui.visuals());
    if let Some(nr) = path_node {
        if curves.evolute {
            for piece in doc.evolute(nr) {
                paint_curve(painter, vt, &piece, Stroke::new(1.5, evolute));
            }
        }
        if curves.hodograph
            && let Some(hodograph) = doc.hodograph(nr)
        {
            let stroke = Stroke::new(1.0, velocity.gamma_multiply(0.6));
            paint_curve(painter, vt, &hodograph.tips, stroke);
            if let (Some(p), Some(&tip)) = (doc.node_position(frame, nr), hodograph.tips.get(frame))
            {
                let (p, tip) = (to_pos(vt, p), to_pos(vt, tip));
                let stroke = Stroke::new(2.0, velocity);
                painter.line_segment([p, tip], stroke);
                if p.distance(tip) > 2.0 * NODE_RADIUS {
                    paint_arrow_head(painter, tip, (tip - p).normalized(), stroke);
                }
            }
        }
    }
    if let Some(c) = curves.centrodes.and_then(|nr| doc.centrodes(nr, frame)) {
        for (pieces, color) in [(&c.fixed, fixed), (&c.moving, moving)] {
            for piece in pieces {
                paint_curve(painter, vt, piece, Stroke::new(1.5, color));
            }
        }
        if let Some(center) = c.center {
            painter.circle_filled(to_pos(vt, center), NODE_RADIUS, moving);
        }
    }
}

/// Colors of the velocity, the evolute, and the fixed and moving centrode.
pub fn curve_colors(visuals: &egui::Visuals) -> [Color32; 4] {
    if visuals.dark_mode {
        [
            Color32::from_rgb(240, 160, 60),
            Color32::from_rgb(190, 140, 240),
            Color32::from_rgb(90, 190, 130),
            Color32::from_rgb(235, 110, 130),
        ]
    } else {
        [
            Color32::from_rgb(190, 100, 0),
            Color32::from_rgb(120, 60, 190),
            Color32::from_rgb(20, 125, 65),
            Color32::from_rgb(190, 40, 70),
        ]
    }
}

pub fn paint_node(painter: &Painter, center: Pos2, fill: Color32, line: Color32) {
    painter.circle(center, NODE_RADIUS, fill, Stroke::new(1.5, line));
}

/// Triangle for a fixed node, a line under or beside a node fixed in one axis.
pub fn paint_support(painter: &Painter, fixed: (bool, bool), c: Pos2, color: Color32) {
    let s = SUPPORT_SIZE;
    let stroke = Stroke::new(1.5, color);
    match fixed {
        (true, true) => {
            let pts = vec![
                c,
                Pos2::new(c.x - s, c.y + 1.6 * s),
                Pos2::new(c.x + s, c.y + 1.6 * s),
            ];
            painter.add(Shape::convex_polygon(pts, Color32::TRANSPARENT, stroke));
        }
        // Fixed y: guide below the node, along x.
        (false, true) => {
            painter.line_segment(
                [
                    Pos2::new(c.x - 2.0 * s, c.y + s),
                    Pos2::new(c.x + 2.0 * s, c.y + s),
                ],
                stroke,
            );
        }
        // Fixed x: guide beside the node, along y.
        (true, false) => {
            painter.line_segment(
                [
                    Pos2::new(c.x - s, c.y - 2.0 * s),
                    Pos2::new(c.x - s, c.y + 2.0 * s),
                ],
                stroke,
            );
        }
        (false, false) => {}
    }
}

/// Curved arrow around a driven joint; counter-clockwise when `positive`.
pub fn paint_rotary_drive(painter: &Painter, c: Pos2, positive: bool, color: Color32) {
    const POINTS: u8 = 24;
    // Three quarters of a turn; the screen y axis points down.
    let sign = if positive { -1.0 } else { 1.0 };
    let at = |i: u8| {
        let a = sign * 1.5 * std::f32::consts::PI * f32::from(i) / f32::from(POINTS);
        c + DRIVE_RADIUS * Vec2::angled(a)
    };
    let stroke = Stroke::new(2.0, color);
    painter.line((0..=POINTS).map(at).collect(), stroke);
    let tip = at(POINTS);
    let dir = (tip - at(POINTS - 2)).normalized();
    paint_arrow_head(painter, tip, dir, stroke);
}

/// Arrow along a link whose length is driven.
pub fn paint_length_drive(painter: &Painter, a: Pos2, b: Pos2, positive: bool, color: Color32) {
    let dir = if positive { b - a } else { a - b }.normalized();
    let mid = a + 0.5 * (b - a) + DRIVE_RADIUS * dir.rot90();
    let half = 1.5 * DRIVE_RADIUS * dir;
    let stroke = Stroke::new(2.0, color);
    painter.line_segment([mid - half, mid + half], stroke);
    paint_arrow_head(painter, mid + half, dir, stroke);
}

fn paint_arrow_head(painter: &Painter, tip: Pos2, dir: Vec2, stroke: Stroke) {
    for side in [dir.rot90(), -dir.rot90()] {
        painter.line_segment([tip, tip - 6.0 * dir + 4.0 * side], stroke);
    }
}

/// Square grid with `spacing` in model units; the axes are drawn stronger.
pub fn paint_grid(painter: &Painter, vt: &ViewTransform, rect: Rect, spacing: f64, color: Color32) {
    let min = to_model(vt, rect.left_bottom());
    let max = to_model(vt, rect.right_top());
    let count = (max[0] - min[0]).max(max[1] - min[1]) / spacing;
    if !count.is_finite() || count > MAX_GRID_LINES {
        return;
    }
    let stroke = |v: f64| {
        let strength = if v.abs() < 0.5 * spacing { 0.6 } else { 0.2 };
        Stroke::new(1.0, color.gamma_multiply(strength))
    };
    for axis in 0..2 {
        let mut k = (min[axis] / spacing).ceil();
        while k * spacing <= max[axis] {
            let v = k * spacing;
            let p = to_pos(vt, [v, v]);
            if axis == 0 {
                painter.vline(p.x, rect.y_range(), stroke(v));
            } else {
                painter.hline(rect.x_range(), p.y, stroke(v));
            }
            k += 1.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wheel(x: f32, radius: f32) -> WheelMark {
        WheelMark {
            center: Pos2::new(x, 0.0),
            radius,
            turned: 0.0,
        }
    }

    #[test]
    fn belt_touches_both_wheels() {
        let (a, b) = (wheel(0.0, 30.0), wheel(100.0, 10.0));
        for kind in [BeltKind::Open, BeltKind::Crossed] {
            let lines = belt_lines(a, b, kind);
            assert_eq!(lines.len(), 2);
            for [p, q] in lines {
                let along = (q - p).normalized();
                for (w, end) in [(a, p), (b, q)] {
                    let spoke = end - w.center;
                    assert!((spoke.length() - w.radius).abs() < 1e-3);
                    assert!(spoke.dot(along).abs() < 1e-3, "tangent");
                }
                // A crossed belt passes between the centres.
                assert_eq!(p.y * q.y < 0.0, kind == BeltKind::Crossed);
            }
        }
        assert!(belt_lines(a, wheel(5.0, 10.0), BeltKind::Open).is_empty());
        assert!(belt_lines(a, wheel(0.0, 30.0), BeltKind::Open).is_empty());
    }
}
