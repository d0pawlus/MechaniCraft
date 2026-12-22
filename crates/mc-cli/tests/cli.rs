//! End-to-end tests of the `mcraft` binary.

use std::fs;
use std::path::Path;
use std::process::Output;

use assert_cmd::Command;
use tempfile::TempDir;

/// Hand-written slider-crank in the SAM layout (copied from the import tests).
const SLIDER_CRANK: &str = "SAMASCII
802
BUILDNRREAD:8.0.0.1
CREATORTYPE_PRO
 ELEMGROUPS:
  ELEMGRP:
   ELEMLIST:
    BEAM:
     NR:1
     N1:1
     N2:2
     A1:1001
     A2:1002
     ENDOBJ
    BEAM:
     NR:2
     N1:2
     N2:3
     A1:1003
     A2:1004
     ENDOBJ
    ROTMOTOR:
     NR:3
     A1:1005
     A2:1001
     FIXED:0
     ENDOBJ
    ENDOBJ
   ENDOBJ
  ENDOBJ
DOFLIST:
 FIRSTANGLENR:1000
 NODE:
  NR:1
  FIXAXIS:3
  X:0
  Y:0.05
 NODE:
  NR:2
  FIXAXIS:0
  X:0.0877582561890373
  Y:0.0979425538604203
 NODE:
  NR:3
  FIXAXIS:2
  X:0.4
  Y:0
 ANGLE:
  NR:1001
  FIXAXIS:0
  A:0.5
 ANGLE:
  NR:1002
  FIXAXIS:0
  A:0.5
 ANGLE:
  NR:1003
  FIXAXIS:0
  A:-0.3
 ANGLE:
  NR:1004
  FIXAXIS:0
  A:-0.3
 ANGLE:
  NR:1005
  FIXAXIS:4
  A:0
INPUT:
 MAXIM:10
 MOTIONBLOCK:
  EDNR:3
  AXIS:0
  KIND:1
  CURVELIST:
  CLINEAR:
   NSTEPS:36
   CTIME:1
   MOTION:6.283185307179586
   ENDOBJ
WCS:
 DEFAULT:
ENDSAM
";

/// Same mechanism but with a `GEAR` element, which the importer rejects.
const WITH_GEAR: &str = "SAMASCII
802
DOFLIST:
 FIRSTANGLENR:1000
ELEMGROUPS:
  ELEMGRP:
   ELEMLIST:
    GEAR:
     NR:3
     ENDOBJ
    ENDOBJ
   ENDOBJ
  ENDOBJ
ENDSAM
";

/// Slider-crank with a mass on node 3 and gravity pointing down.
fn slider_crank_loaded() -> String {
    SLIDER_CRANK
        .replace(
            "  X:0.4\n  Y:0\n",
            "  X:0.4\n  Y:0\n  MASS:\n   MASSVALUE:3\n",
        )
        .replace(
            "WCS:\n",
            "GRAVITY:\n VALUE:9.81\n ANGLE:-1.5707963267948966\nWCS:\n",
        )
}

fn write_file(dir: &Path, name: &str, text: &str) {
    fs::write(dir.join(name), text).unwrap();
}

fn run(args: &[&str]) -> Output {
    Command::cargo_bin("mcraft")
        .unwrap()
        .args(args)
        .output()
        .unwrap()
}

fn stdout_of(output: &Output) -> String {
    String::from_utf8(output.stdout.clone()).unwrap()
}

fn stderr_of(output: &Output) -> String {
    String::from_utf8(output.stderr.clone()).unwrap()
}

#[test]
fn analyze_writes_csv() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("demo (1).sam");
    fs::write(&input, SLIDER_CRANK).unwrap();
    let out = dir.path().join("out.csv");

    let output = run(&[
        "analyze",
        input.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );

    let csv = fs::read_to_string(&out).unwrap();
    let lines: Vec<&str> = csv.split('\n').collect();
    // 37 states plus header; the file ends with a newline.
    assert_eq!(lines.len(), 39);
    assert_eq!(lines[38], "");
    assert_eq!(
        lines[0],
        "step,t,X1,Y1,VX1,VY1,AX1,AY1,X2,Y2,VX2,VY2,AX2,AY2,X3,Y3,VX3,VY3,AX3,AY3"
    );
    assert!(
        lines[1].starts_with("0,0.000000000000e0,"),
        "row = {}",
        lines[1]
    );
    assert_eq!(lines[1].split(',').count(), 2 + 6 * 3);
}

#[test]
fn analyze_selected_nodes_are_ascending() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("demo.sam");
    fs::write(&input, SLIDER_CRANK).unwrap();

    let output = run(&["analyze", input.to_str().unwrap(), "--nodes", "3,2"]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
    let stdout = stdout_of(&output);
    assert_eq!(
        stdout.lines().next().unwrap(),
        "step,t,X2,Y2,VX2,VY2,AX2,AY2,X3,Y3,VX3,VY3,AX3,AY3"
    );
    assert_eq!(stdout.lines().count(), 38);
}

#[test]
fn analyze_unknown_node_fails_with_exit_1() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("demo.sam");
    fs::write(&input, SLIDER_CRANK).unwrap();

    let output = run(&["analyze", input.to_str().unwrap(), "--nodes", "99"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr_of(&output).contains("99"),
        "stderr = {}",
        stderr_of(&output)
    );
}

#[test]
fn analyze_unsupported_input_fails_with_exit_1() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("gear.sam");
    fs::write(&input, WITH_GEAR).unwrap();

    let output = run(&["analyze", input.to_str().unwrap()]);
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr_of(&output).contains("GEAR"),
        "stderr = {}",
        stderr_of(&output)
    );
}

#[test]
fn check_reports_unsupported_without_failing() {
    let dir = TempDir::new().unwrap();
    write_file(dir.path(), "gear.sam", WITH_GEAR);

    let output = run(&["check", dir.path().to_str().unwrap()]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
    let stdout = stdout_of(&output);
    let gear_line = WITH_GEAR.lines().position(|l| l.trim() == "GEAR:").unwrap() + 1;
    assert!(
        stdout.contains(&format!(
            "UNSUPPORTED  gear.sam  element GEAR at line {gear_line}"
        )),
        "stdout = {stdout}"
    );
    assert!(
        stdout.contains("1 files: 0 OK, 1 UNSUPPORTED, 0 FAILED"),
        "stdout = {stdout}"
    );
}

#[test]
fn check_summarises_and_fails_only_on_failed() {
    let dir = TempDir::new().unwrap();
    write_file(dir.path(), "a_slider.SAM", SLIDER_CRANK);
    write_file(dir.path(), "b_gear.sam", WITH_GEAR);
    write_file(dir.path(), "c_broken.sam", "SAMASCII\n802\nENDSAM\n");
    write_file(dir.path(), "notes.txt", "ignored");

    let output = run(&["check", dir.path().to_str().unwrap()]);
    assert_eq!(output.status.code(), Some(1));
    let stdout = stdout_of(&output);
    let lines: Vec<&str> = stdout.lines().collect();
    assert_eq!(lines.len(), 4, "stdout = {stdout}");
    assert!(
        lines[0].starts_with("OK  a_slider.SAM  37"),
        "line = {}",
        lines[0]
    );
    assert!(
        lines[1].starts_with("UNSUPPORTED  b_gear.sam  "),
        "line = {}",
        lines[1]
    );
    assert!(
        lines[2].starts_with("FAILED  c_broken.sam  "),
        "line = {}",
        lines[2]
    );
    assert_eq!(lines[3], "3 files: 1 OK, 1 UNSUPPORTED, 1 FAILED");
}

#[test]
fn analyze_unparseable_nodes_exits_with_1() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("demo.sam");
    fs::write(&input, SLIDER_CRANK).unwrap();

    // Usage errors must exit 1; clap's default 2 would collide with "partial CSV".
    let output = run(&["analyze", input.to_str().unwrap(), "--nodes", "abc"]);
    assert_eq!(
        output.status.code(),
        Some(1),
        "stderr = {}",
        stderr_of(&output)
    );
}

#[test]
fn analyze_missing_file_argument_exits_with_1() {
    let output = run(&["analyze"]);
    assert_eq!(
        output.status.code(),
        Some(1),
        "stderr = {}",
        stderr_of(&output)
    );
}

#[test]
fn help_exits_with_0() {
    let output = run(&["--help"]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
}

#[test]
fn analyze_row_zero_matches_file_coordinates() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("demo.sam");
    fs::write(&input, SLIDER_CRANK).unwrap();

    let output = run(&["analyze", input.to_str().unwrap(), "--nodes", "1,3"]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
    let stdout = stdout_of(&output);
    let mut lines = stdout.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let row: Vec<f64> = lines
        .next()
        .unwrap()
        .split(',')
        .skip(1) // step index
        .map(|v| v.parse().unwrap())
        .collect();
    // Column lookup by header name; the first column is `step`, which is skipped above.
    let value = |name: &str| -> f64 {
        let idx = header.iter().position(|h| *h == name).unwrap();
        row[idx - 1]
    };
    // Node 1 is fixed in both axes at its file coordinates (X:0, Y:0.05).
    assert!((value("X1") - 0.0).abs() < 1e-9, "X1 = {}", value("X1"));
    assert!((value("Y1") - 0.05).abs() < 1e-9, "Y1 = {}", value("Y1"));
    assert_eq!(value("VX1"), 0.0);
    // Node 3 slides horizontally from its file coordinate X:0.4 with Y fixed at 0.
    assert!((value("X3") - 0.4).abs() < 1e-9, "X3 = {}", value("X3"));
    assert!(value("Y3").abs() < 1e-9, "Y3 = {}", value("Y3"));
}

#[test]
fn analyze_partial_result_exits_with_2() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("runaway.sam");
    // Exit 2 is triggered by an input far outside the reachable range: a
    // rotation of 1e6 rad in one second is not reachable from the previous
    // configuration, so Newton stops with no convergence after a few steps.
    fs::write(
        &input,
        SLIDER_CRANK.replace("MOTION:6.283185307179586", "MOTION:1000000"),
    )
    .unwrap();
    let out = dir.path().join("partial.csv");

    let output = run(&[
        "analyze",
        input.to_str().unwrap(),
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        output.status.code(),
        Some(2),
        "stderr = {}",
        stderr_of(&output)
    );
    assert!(
        stderr_of(&output).contains("incomplete"),
        "stderr = {}",
        stderr_of(&output)
    );

    let csv = fs::read_to_string(&out).unwrap();
    let rows = csv.lines().count();
    assert!((2..38).contains(&rows), "rows = {rows}");
    assert!(csv.starts_with("step,t,X1,Y1"));
}

#[test]
fn analyze_forces_adds_columns() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("loaded.sam");
    fs::write(&input, slider_crank_loaded()).unwrap();
    let out = dir.path().join("out.csv");

    let output = run(&[
        "analyze",
        input.to_str().unwrap(),
        "--forces",
        "-o",
        out.to_str().unwrap(),
    ]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );

    let csv = fs::read_to_string(&out).unwrap();
    let lines: Vec<&str> = csv.split('\n').collect();
    assert_eq!(lines.len(), 39);
    assert!(
        lines[0].ends_with(",DRV3,PWR3,RX1,RY1,RY3,RA1005,N1,N2"),
        "header = {}",
        lines[0]
    );
    let width = lines[0].split(',').count();
    for row in &lines[1..38] {
        let cells: Vec<&str> = row.split(',').collect();
        assert_eq!(cells.len(), width);
        for cell in cells {
            assert!(cell.parse::<f64>().unwrap().is_finite(), "cell = {cell}");
        }
    }

    // Physics: the frame balances the drive and, with the slider guided along
    // x, the supports carry the weight and the vertical inertia (none: only
    // node 3 has a mass and it moves horizontally).
    let column = |name: &str| lines[0].split(',').position(|h| h == name).unwrap();
    let [drv, ry1, ry3, ra] = ["DRV3", "RY1", "RY3", "RA1005"].map(column);
    let mut largest = 0.0_f64;
    for row in &lines[1..38] {
        let v: Vec<f64> = row.split(',').map(|c| c.parse().unwrap()).collect();
        let scale = 1.0 + v[ry1].abs() + v[drv].abs();
        assert!((v[ry1] + v[ry3] - 3.0 * 9.81).abs() < 1e-6 * scale);
        assert!((v[ra] - v[drv]).abs() < 1e-6 * scale);
        largest = largest.max(v[drv].abs());
    }
    assert!(largest > 0.1, "DRV3 stays below {largest}");
}

#[test]
fn analyze_without_forces_is_unchanged() {
    let dir = TempDir::new().unwrap();
    let input = dir.path().join("loaded.sam");
    fs::write(&input, slider_crank_loaded()).unwrap();

    let output = run(&["analyze", input.to_str().unwrap()]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
    let header = stdout_of(&output).lines().next().unwrap().to_owned();
    assert!(!header.contains("DRV"), "header = {header}");
    assert!(header.ends_with(",AY3"), "header = {header}");
}

#[test]
fn check_runs_kinetostatics() {
    let dir = TempDir::new().unwrap();
    let text = SLIDER_CRANK.replace(
        "  X:0.4\n  Y:0\n",
        "  X:0.4\n  Y:0\n  FORCEBLOCK:\n   EDNR:3\n   ISTORQUE:1\n   ARGTYPE:2\n   DISABLED:0\n",
    );
    write_file(dir.path(), "loaded.sam", &text);

    let output = run(&["check", dir.path().to_str().unwrap()]);
    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr = {}",
        stderr_of(&output)
    );
    let stdout = stdout_of(&output);
    assert!(stdout.contains("UNSUPPORTED"), "stdout = {stdout}");
    assert!(
        stdout.contains("external torque at line"),
        "stdout = {stdout}"
    );
}

/// Four-bar linkage whose gas spring is squeezed below its empty length.
fn four_bar_with_crushed_gas_spring() -> String {
    let mut s = mc_edit::from_json(four_bar_with_spring().as_bytes()).unwrap();
    let nr = s.connectors[0].nr;
    // Nodes 2 and 4 come as close as 0.3, the spring needs 0.32.
    s.edit_connector(nr, |c| {
        c.law = mc_edit::ConnectorLaw::GasSpring {
            force: 100.0,
            length: 0.42,
            column: 0.1,
            exponent: 1.3,
        }
    })
    .unwrap();
    mc_edit::to_json(&s)
}

#[test]
fn forces_that_stop_early_give_a_partial_table() {
    let dir = TempDir::new().unwrap();
    write_file(
        dir.path(),
        "gas.mcraft",
        &four_bar_with_crushed_gas_spring(),
    );
    let file = dir.path().join("gas.mcraft");
    let file = file.to_str().unwrap();

    let motion = run(&["analyze", file]);
    assert_eq!(motion.status.code(), Some(0), "{}", stderr_of(&motion));
    let forces = run(&["analyze", file, "--forces"]);
    assert_eq!(forces.status.code(), Some(2), "{}", stderr_of(&forces));
    assert!(stderr_of(&forces).contains("compressed too far"));
    let rows = |o: &Output| stdout_of(o).lines().count();
    assert!((2..rows(&motion)).contains(&rows(&forces)));

    let check = run(&["check", dir.path().to_str().unwrap()]);
    assert_eq!(check.status.code(), Some(1));
    let text = stdout_of(&check);
    assert!(
        text.contains("FAILED  gas.mcraft  kinetostatics: "),
        "{text}"
    );
}

/// Four-bar linkage with a spring between nodes 2 and 4, made by the editor.
fn four_bar_with_spring() -> String {
    use mc_edit::{End, LinkShape, Sketch, to_json};
    let mut s = Sketch::default();
    let beam = LinkShape::Beam;
    s.add_link(beam, End::Point([0.0, 0.0]), End::Point([0.0, 0.1]))
        .unwrap();
    s.add_link(beam, End::Node(2), End::Point([0.35, 0.25]))
        .unwrap();
    s.add_link(beam, End::Node(3), End::Point([0.4, 0.0]))
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_support(4, true, true).unwrap();
    s.add_drive(1).unwrap();
    s.add_connector(End::Node(2), End::Node(4)).unwrap();
    to_json(&s)
}

#[test]
fn native_projects_are_analysed_with_their_connectors() {
    let dir = TempDir::new().unwrap();
    write_file(dir.path(), "bar.mcraft", &four_bar_with_spring());
    let file = dir.path().join("bar.mcraft");
    let out = run(&["analyze", file.to_str().unwrap(), "--forces"]);
    assert!(out.status.success(), "{}", stderr_of(&out));
    let text = stdout_of(&out);
    let rows: Vec<Vec<&str>> = text.lines().map(|l| l.split(',').collect()).collect();
    let spring = rows[0].iter().position(|c| c.starts_with('E')).unwrap();
    assert!(rows[0][spring + 1].starts_with('F'), "{:?}", rows[0]);
    // Distance of (0, 0.1) from (0.4, 0).
    let length: f64 = rows[1][spring].parse().unwrap();
    assert!((length - 0.4f64.hypot(0.1)).abs() < 1e-9);

    let plain = run(&["analyze", file.to_str().unwrap()]);
    assert_eq!(stdout_of(&plain).lines().count(), rows.len());
    let check = run(&["check", dir.path().to_str().unwrap()]);
    assert!(stdout_of(&check).contains("OK  bar.mcraft"));
    write_file(dir.path(), "bad.mcraft", "{}");
    let check = run(&["check", dir.path().to_str().unwrap()]);
    assert!(stdout_of(&check).contains("FAILED  bad.mcraft"));
}
