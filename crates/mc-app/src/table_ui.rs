//! Editable tables of numbers with an increasing first column.

use eframe::egui;

use crate::edit_ui::decimal;

/// Header, drag speed and unit factor of a column. Values are shown multiplied
/// by the factor.
#[derive(Debug, Clone, Copy)]
pub struct Column {
    pub name: &'static str,
    pub speed: f64,
    pub factor: f64,
}

impl Column {
    pub const fn new(name: &'static str, speed: f64) -> Self {
        Self {
            name,
            speed,
            factor: 1.0,
        }
    }

    /// Column of angles, stored in radians and shown in degrees.
    pub const fn degrees(name: &'static str) -> Self {
        Self {
            name,
            speed: 1.0,
            factor: 180.0 / std::f64::consts::PI,
        }
    }
}

/// Shows `rows` for editing and returns whether they changed. At least
/// `min_rows` stay.
pub fn table<const N: usize>(
    ui: &mut egui::Ui,
    id: &str,
    rows: &mut Vec<[f64; N]>,
    columns: [Column; N],
    min_rows: usize,
) -> bool {
    let mut changed = false;
    let mut remove = None;
    egui::Grid::new(id).num_columns(N + 1).show(ui, |ui| {
        for c in &columns {
            ui.weak(c.name);
        }
        ui.end_row();
        for i in 0..rows.len() {
            for (axis, column) in columns.iter().enumerate() {
                let old = rows[i][axis] * column.factor;
                let mut new = old;
                // The first column stays in order.
                let range = if axis == 0 {
                    let before = i.checked_sub(1).map_or(f64::MIN, |k| rows[k][0]);
                    let after = rows.get(i + 1).map_or(f64::MAX, |r| r[0]);
                    before..=after
                } else {
                    f64::MIN..=f64::MAX
                };
                ui.add(
                    egui::DragValue::new(&mut new)
                        .speed(column.speed)
                        .range(range)
                        .update_while_editing(false)
                        .custom_formatter(|v, _| decimal(v)),
                );
                if decimal(new) != decimal(old) {
                    rows[i][axis] = new / column.factor;
                    changed = true;
                }
            }
            if rows.len() > min_rows && ui.small_button("−").on_hover_text("Remove row").clicked()
            {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        rows.remove(i);
        changed = true;
    }
    if ui.small_button("Add row").clicked() {
        add_row(rows);
        changed = true;
    }
    changed
}

/// Splits the longest interval in the middle; a single row is repeated one
/// unit further.
fn add_row<const N: usize>(rows: &mut Vec<[f64; N]>) {
    let length = |i: &usize| rows[i + 1][0] - rows[*i][0];
    let widest = (0..rows.len().saturating_sub(1)).max_by(|a, b| length(a).total_cmp(&length(b)));
    if let Some(i) = widest {
        let (p, q) = (rows[i], rows[i + 1]);
        rows.insert(i + 1, std::array::from_fn(|k| 0.5 * (p[k] + q[k])));
    } else if let Some(&(mut row)) = rows.last() {
        row[0] += 1.0;
        rows.push(row);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_rows_split_the_longest_interval() {
        let mut rows = vec![[0.0, 0.0], [0.4, 1.0], [1.0, 0.0]];
        add_row(&mut rows);
        assert_eq!(rows[2], [0.7, 0.5]);
        assert_eq!(rows.len(), 4);
    }

    #[test]
    fn a_single_row_is_repeated_later() {
        let mut rows = vec![[2.0, 5.0, 1.0]];
        add_row(&mut rows);
        assert_eq!(rows, [[2.0, 5.0, 1.0], [3.0, 5.0, 1.0]]);
    }
}
