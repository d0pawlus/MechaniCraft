//! Editable tables of numbers with an increasing first column.

use eframe::egui;

use mc_view::Formula;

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

/// Number without a label; returns a new value when it was changed.
pub fn cell(ui: &mut egui::Ui, value: f64, speed: f64) -> Option<f64> {
    let mut new = value;
    ui.add(
        egui::DragValue::new(&mut new)
            .speed(speed)
            .update_while_editing(false)
            .custom_formatter(|v, _| decimal(v)),
    );
    (decimal(new) != decimal(value)).then_some(new)
}

/// Cells of a point in a grid: coordinates and, if `removable`, a button.
/// Returns the changed point and whether it is to be removed.
pub fn point_row(ui: &mut egui::Ui, p: [f64; 2], removable: bool) -> (Option<[f64; 2]>, bool) {
    let cells = p.map(|v| cell(ui, v, 0.001));
    let changed = cells.iter().any(Option::is_some);
    let new = std::array::from_fn(|k| cells[k].unwrap_or(p[k]));
    let remove = removable && ui.small_button("−").on_hover_text("Remove point").clicked();
    (changed.then_some(new), remove)
}

/// Text field for a formula; returns a new text when the field is left. A
/// mistake is shown while typing.
pub fn formula_field(ui: &mut egui::Ui, id: &str, text: &str) -> Option<String> {
    let id = ui.make_persistent_id(id);
    let typed = ui.data(|d| d.get_temp::<String>(id));
    let mut new = typed.unwrap_or_else(|| text.to_owned());
    let field = egui::TextEdit::singleline(&mut new).id(id.with("field"));
    let response = ui.add(field.hint_text("formula").desired_width(f32::INFINITY));
    if response.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, new.clone()));
    } else {
        ui.data_mut(|d| d.remove_temp::<String>(id));
    }
    if !new.trim().is_empty()
        && let Err(why) = Formula::parse(&new)
    {
        ui.colored_label(ui.visuals().warn_fg_color, why.to_string());
    }
    (response.lost_focus() && new != text).then_some(new)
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
