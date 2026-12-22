//! Exported files hold what is on the screen.

use mc_view::{Derivative, load};

const DEMO: &str = include_str!("../../../fixtures/demo/slider-crank.sam");

#[test]
fn dxf_holds_the_links_of_the_frame() {
    let doc = load("demo", DEMO.as_bytes()).unwrap();
    let text = doc.dxf(30, Some(2));
    assert!(text.contains("MCRAFT_PATH") && text.contains("MCRAFT_SUPPORTS"));
    let found = mc_dxf::read(text.as_bytes()).unwrap();
    assert!(found.skipped.is_empty());
    let links = doc.link_segments(30);
    assert_eq!(found.lines.len(), links.len());
    for (line, link) in found.lines.iter().zip(links) {
        for (p, q) in line
            .ends
            .iter()
            .flatten()
            .zip([link.p, link.q].as_flattened())
        {
            assert!((p - q).abs() < 1e-9);
        }
    }
}

#[test]
fn csv_has_a_row_per_frame_and_a_column_per_channel() {
    let doc = load("demo", DEMO.as_bytes()).unwrap();
    let formulas = ["max(x3, 0)".to_owned(), "x99".to_owned()];
    let text = doc.csv(&formulas);
    let mut lines = text.lines();
    let header = lines.next().unwrap();
    assert!(
        header.starts_with("t,") && header.ends_with(",\"max(x3, 0)\""),
        "{header}"
    );
    assert!(!header.contains("x99"), "unknown names are left out");
    let columns = 1 + doc.channels().len() + 1;
    let x3 = doc.node_channel(3, 'x', Derivative::Value).unwrap();
    let column = 1 + doc.channels().iter().position(|&c| c == x3).unwrap();
    let rows: Vec<Vec<f64>> = lines
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), doc.frame_count());
    for (row, [t, x]) in rows.iter().zip(doc.samples(x3)) {
        assert_eq!(row.len(), columns);
        assert!((row[0] - t).abs() < 1e-12 && (row[column] - x).abs() < 1e-12);
    }
}
