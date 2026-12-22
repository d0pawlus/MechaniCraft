//! Points and vectors in the plane.

pub type Point = [f64; 2];

pub fn add(a: Point, b: Point) -> Point {
    [a[0] + b[0], a[1] + b[1]]
}

pub fn sub(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

pub fn scale(a: Point, k: f64) -> Point {
    [k * a[0], k * a[1]]
}

pub fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

pub fn cross(a: Point, b: Point) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

pub fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Vector of the given length and direction.
pub fn polar(length: f64, angle: f64) -> Point {
    [length * angle.cos(), length * angle.sin()]
}

pub fn rotate(a: Point, angle: f64) -> Point {
    let (sin, cos) = angle.sin_cos();
    [cos * a[0] - sin * a[1], sin * a[0] + cos * a[1]]
}

pub fn direction(from: Point, to: Point) -> f64 {
    let d = sub(to, from);
    d[1].atan2(d[0])
}

/// `point` given as shares of the vector from `a` to `b` and of that vector
/// turned by 90 degrees.
pub fn on_body(a: Point, b: Point, [along, across]: [f64; 2]) -> Point {
    let d = sub(b, a);
    add(a, add(scale(d, along), scale([-d[1], d[0]], across)))
}

/// Inverse of [`on_body`].
pub fn body_shares(a: Point, b: Point, point: Point) -> [f64; 2] {
    let (d, e) = (sub(b, a), sub(point, a));
    let length2 = dot(d, d);
    [dot(d, e) / length2, cross(d, e) / length2]
}

/// Centre of the circle through three points; `None` when they are (almost)
/// on a line or coincide.
pub fn circle_center(p: [Point; 3]) -> Option<Point> {
    let (u, v) = (sub(p[1], p[0]), sub(p[2], p[0]));
    let area2 = cross(u, v);
    let size = distance(p[0], p[1])
        .max(distance(p[0], p[2]))
        .max(distance(p[1], p[2]));
    if area2.abs() <= 1e-6 * size * size || !area2.is_finite() {
        return None;
    }
    let (u2, v2) = (dot(u, u), dot(v, v));
    let offset = [
        (v[1] * u2 - u[1] * v2) / (2.0 * area2),
        (u[0] * v2 - v[0] * u2) / (2.0 * area2),
    ];
    Some(add(p[0], offset))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circle_through_three_points() {
        let center = [2.0, -1.0];
        let points = [0.3, 1.7, 4.0].map(|a| add(center, polar(5.0, a)));
        assert!(distance(circle_center(points).unwrap(), center) < 1e-12);
        assert_eq!(circle_center([[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]]), None);
        assert_eq!(circle_center([[1.0, 1.0]; 3]), None);
    }

    #[test]
    fn body_coordinates_round_trip() {
        let (a, b, p) = ([1.0, 2.0], [3.0, 3.0], [0.5, 7.0]);
        assert!(distance(on_body(a, b, body_shares(a, b, p)), p) < 1e-12);
    }
}
