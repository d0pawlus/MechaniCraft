//! Drawings are written so that they can be read back.

use mc_dxf::{DxfError, Entity, Shape, is_dxf, read, write};

fn entity(layer: &str, shape: Shape) -> Entity {
    Entity {
        layer: layer.to_owned(),
        shape,
    }
}

/// File with `entities` and an optional unit.
fn file(unit: Option<i32>, entities: &str) -> String {
    let header = unit.map_or(String::new(), |u| {
        format!("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n{u}\n0\nENDSEC\n")
    });
    format!("{header}0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n")
}

fn ends(text: &str) -> Vec<[[f64; 2]; 2]> {
    let found = read(text.as_bytes()).unwrap();
    found.lines.into_iter().map(|l| l.ends).collect()
}

#[test]
fn written_lines_are_read_back() {
    let text = write(&[
        entity("LINKS", Shape::Line([[0.0, 0.1], [-0.25, 0.3]])),
        entity(
            "LINKS",
            Shape::Polyline(vec![[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]]),
        ),
        entity("MCRAFT_PATH", Shape::Polyline(vec![[0.0, 0.0], [5.0, 5.0]])),
        entity("LINKS", Shape::Point([f64::NAN, 0.0])),
        entity(
            "LINKS",
            Shape::Circle {
                center: [0.1, 0.1],
                radius: 0.05,
            },
        ),
    ]);
    assert!(is_dxf(text.as_bytes()));
    assert!(text.contains("\n-250.000000\n"), "millimetres");
    assert!(!text.contains("NaN"));
    let found = read(text.as_bytes()).unwrap();
    let lines: Vec<_> = found.lines.iter().map(|l| l.ends).collect();
    assert_eq!(
        lines,
        [
            [[0.0, 0.1], [-0.25, 0.3]],
            [[0.0, 0.0], [1.0, 0.0]],
            [[1.0, 0.0], [1.0, 2.0]],
        ]
    );
    assert!(found.lines.iter().all(|l| l.layer == "LINKS"));
    assert_eq!(
        found.skipped.into_iter().collect::<Vec<_>>(),
        [("CIRCLE".to_owned(), 1)]
    );
}

#[test]
fn units_of_the_drawing_are_used() {
    let line = "0\nLINE\n8\n0\n10\n0\n20\n0\n11\n10\n21\n0\n";
    for (unit, length) in [
        (None, 0.01),
        (Some(4), 0.01),
        (Some(1), 0.254),
        (Some(6), 10.0),
    ] {
        let found = ends(&file(unit, line));
        assert!((found[0][1][0] - length).abs() < 1e-12, "{unit:?}");
    }
}

#[test]
fn closed_and_curved_polylines() {
    // A triangle whose second side is an arc.
    let light =
        "0\nLWPOLYLINE\n8\nA\n90\n3\n70\n1\n10\n0\n20\n0\n10\n1\n20\n0\n42\n0.5\n10\n1\n20\n1\n";
    let found = read(file(Some(6), light).as_bytes()).unwrap();
    let lines: Vec<_> = found.lines.iter().map(|l| l.ends).collect();
    assert_eq!(lines, [[[0.0, 0.0], [1.0, 0.0]], [[1.0, 1.0], [0.0, 0.0]]]);
    assert_eq!(found.skipped["curved polyline part"], 1);
    // Drawn from behind.
    let mirrored = light.replace("90\n3\n", "90\n3\n230\n-1.0\n");
    assert_eq!(
        ends(&file(Some(6), &mirrored))[0],
        [[0.0, 0.0], [-1.0, 0.0]]
    );
}

#[test]
fn pages_and_other_entities_are_left_out() {
    let text = file(
        None,
        "0\nLINE\n67\n1\n10\n0\n20\n0\n11\n1\n21\n1\n0\nARC\n10\n0\n20\n0\n40\n1\n0\nARC\n40\n2\n0\nTEXT\n1\nLINE\n",
    );
    let found = read(text.as_bytes()).unwrap();
    assert!(found.lines.is_empty());
    assert_eq!((found.skipped["ARC"], found.skipped["TEXT"]), (2, 1));
}

#[test]
fn broken_files_say_what_is_wrong() {
    let error = |text: &str| read(text.as_bytes()).unwrap_err();
    assert_eq!(error("AutoCAD Binary DXF\r\n\u{1a}\0"), DxfError::Binary);
    assert_eq!(error("hello\nworld\n"), DxfError::BadCode(1));
    assert_eq!(error("0\nEOF\n"), DxfError::NoEntities);
    assert_eq!(
        error(&file(None, "0\nLINE\n10\nabc\n")),
        DxfError::BadNumber(8)
    );
    // Cut off in the middle: what is there is read.
    assert_eq!(
        ends("0\nSECTION\n2\nENTITIES\n0\nLINE\n10\n1\n11\n2\n").len(),
        1
    );
    assert!(!is_dxf(b"SAMASCII\n802\n") && !is_dxf(b"{}") && !is_dxf(b""));
    assert!(is_dxf(b"999\r\ncomment\r\n  0\r\nSECTION\r\n"));
}
