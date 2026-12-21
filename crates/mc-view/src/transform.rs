//! Mapping between model coordinates (metres, y up) and screen pixels (y down).

use crate::scene::Bounds;

/// Smallest model extent used for fitting, so a single point or a straight
/// horizontal mechanism still gets a finite scale.
const MIN_EXTENT: f64 = 1e-3;

/// Uniform scale plus translation, with the y axis flipped.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ViewTransform {
    /// Pixels per model unit.
    pub scale: f64,
    /// Model point shown at the centre of the screen rectangle.
    center_model: [f64; 2],
    center_screen: [f64; 2],
}

impl ViewTransform {
    /// Largest uniform scale that shows `bounds` inside the screen rectangle
    /// at `origin` with `size`, leaving `margin` pixels on each side, centred.
    pub fn fit(bounds: Bounds, origin: [f64; 2], size: [f64; 2], margin: f64) -> Self {
        let extent = |i: usize| (bounds.max[i] - bounds.min[i]).max(MIN_EXTENT);
        let avail = |i: usize| (size[i] - 2.0 * margin).max(1.0);
        let scale = (avail(0) / extent(0)).min(avail(1) / extent(1));
        let mid = |i: usize| 0.5 * (bounds.min[i] + bounds.max[i]);
        Self {
            scale,
            center_model: [mid(0), mid(1)],
            center_screen: [origin[0] + 0.5 * size[0], origin[1] + 0.5 * size[1]],
        }
    }

    /// Model point at screen position `s`.
    pub fn to_model(&self, s: [f64; 2]) -> [f64; 2] {
        [
            self.center_model[0] + (s[0] - self.center_screen[0]) / self.scale,
            self.center_model[1] - (s[1] - self.center_screen[1]) / self.scale,
        ]
    }

    /// Screen position of model point `p`.
    pub fn to_screen(&self, p: [f64; 2]) -> [f64; 2] {
        [
            self.center_screen[0] + (p[0] - self.center_model[0]) * self.scale,
            self.center_screen[1] - (p[1] - self.center_model[1]) * self.scale,
        ]
    }
}

/// Smallest and largest zoom in pixels per model unit.
const SCALE_RANGE: (f64, f64) = (1e-2, 1e7);
/// Model size shown when there is nothing to fit.
const EMPTY_EXTENT: f64 = 1.0;

/// A movable view: the model point in the middle of the screen and the zoom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub center: [f64; 2],
    /// Pixels per model unit.
    pub scale: f64,
}

impl Camera {
    /// Shows `bounds` in a screen area of `size`, leaving `margin` pixels.
    /// Without bounds it shows one metre around the origin.
    pub fn fit(bounds: Option<Bounds>, size: [f64; 2], margin: f64) -> Self {
        let bounds = bounds.unwrap_or(Bounds {
            min: [-0.5 * EMPTY_EXTENT; 2],
            max: [0.5 * EMPTY_EXTENT; 2],
        });
        let vt = ViewTransform::fit(bounds, [0.0, 0.0], size, margin);
        Self {
            center: vt.center_model,
            scale: vt.scale,
        }
    }

    /// Mapping for a screen rectangle at `origin` with `size`.
    pub fn transform(&self, origin: [f64; 2], size: [f64; 2]) -> ViewTransform {
        ViewTransform {
            scale: self.scale,
            center_model: self.center,
            center_screen: [origin[0] + 0.5 * size[0], origin[1] + 0.5 * size[1]],
        }
    }

    /// Moves the content by `delta` screen pixels.
    pub fn pan(&mut self, delta: [f64; 2]) {
        self.center[0] -= delta[0] / self.scale;
        self.center[1] += delta[1] / self.scale;
    }

    /// Zooms by `factor`, keeping model point `about` in place on screen.
    pub fn zoom(&mut self, factor: f64, about: [f64; 2]) {
        let scale = (self.scale * factor).clamp(SCALE_RANGE.0, SCALE_RANGE.1);
        if !scale.is_finite() {
            return;
        }
        let k = self.scale / scale;
        for (c, a) in self.center.iter_mut().zip(about) {
            *c = a + (*c - a) * k;
        }
        self.scale = scale;
    }

    /// Round grid spacing (1, 2 or 5 times a power of ten) that is at least
    /// `min_pixels` wide on screen.
    pub fn grid_spacing(&self, min_pixels: f64) -> f64 {
        let min = min_pixels / self.scale;
        let power = 10f64.powf(min.log10().floor());
        [1.0, 2.0, 5.0, 10.0]
            .into_iter()
            .map(|m| m * power)
            .find(|&s| s >= min * (1.0 - 1e-9))
            .unwrap_or(10.0 * power)
    }
}
