//! What is drawn over the picture of one floor, and what a click on it picks: the heat
//! map, the node dots and the layout check's findings. The single floor view and each
//! floor of the "All floors" view use the same code.

use botsim_check::Level;
use botsim_export::View;
use botsim_record::SnapshotLine;
use botsim_viewer::{pick_node, pick_robot};
use eframe::egui;

use super::{Mark, ViewerApp, heat_colour, node_tooltip};

/// Where the picture of one floor is on the screen.
pub(super) struct Picture {
    /// The floor (an index into the layout's maps).
    pub(super) map: usize,
    pub(super) view: View,
    pub(super) rect: egui::Rect,
}

impl ViewerApp {
    /// Draw over the picture and act on a click or the pointer on it. The heat map's
    /// colours are scaled by the busiest road of all floors, so floors compare.
    pub(super) fn overlays(
        &mut self,
        ui: &mut egui::Ui,
        response: &egui::Response,
        picture: &Picture,
        snapshot: &SnapshotLine,
    ) {
        let Picture { map, view, rect } = *picture;
        let ppp = ui.ctx().pixels_per_point();
        let painter = ui.painter_at(rect);
        let at = |x: f64, y: f64| {
            let (px, py) = view.to_px(x, y);
            rect.min + egui::vec2(px, py) / ppp
        };
        let layout = &self.recording.layout;
        // the heat map: only the roads, coloured by how long they were reserved (grey
        // little, yellow, red most; the width goes with it), and a red disc at the nodes
        // where robots waited (by how long)
        if let (true, Some(u)) = (self.show_heat, &self.usage) {
            painter.rect_filled(rect, 0.0, egui::Color32::from_rgb(250, 250, 252));
            let max = u.max_edge_share().max(1e-9);
            let mut order: Vec<usize> = (0..layout.edges.len()).collect();
            order.sort_by(|&a, &b| u.edge_share(a).total_cmp(&u.edge_share(b)));
            for e in order {
                let edge = &layout.edges[e];
                let (Some(a), Some(b)) = (layout.nodes.get(edge.start), layout.nodes.get(edge.end))
                else {
                    continue;
                };
                // a ride by lift goes from one floor to another: not a road on either
                if a.map != map || b.map != map {
                    continue;
                }
                let t = (u.edge_share(e) / max).sqrt();
                let stroke = egui::Stroke::new(1.0 + 3.5 * t as f32, heat_colour(t));
                let points: Vec<egui::Pos2> = match edge.paths.first() {
                    Some(p) if p.points.len() >= 2 => {
                        p.points.iter().map(|q| at(q[0], q[1])).collect()
                    }
                    _ => vec![at(a.x, a.y), at(b.x, b.y)],
                };
                painter.add(egui::Shape::line(points, stroke));
            }
            let wait_max = u.max_node_wait_share().max(1e-9);
            for (n, node) in layout.nodes.iter().enumerate() {
                let share = u.node_wait_share(n);
                if node.map != map || share <= 0.0 {
                    continue;
                }
                let t = (share / wait_max).sqrt() as f32;
                painter.circle_filled(
                    at(node.x, node.y),
                    2.0 + 9.0 * t,
                    egui::Color32::from_rgba_unmultiplied(200, 30, 30, 120),
                );
            }
        }
        // the nodes of this floor: a small dot each, the selected node ringed
        for (n, node) in layout.nodes.iter().enumerate() {
            if node.map != map {
                continue;
            }
            let dot = at(node.x, node.y);
            painter.circle_filled(
                dot,
                1.5,
                egui::Color32::from_rgba_unmultiplied(60, 70, 90, 170),
            );
            if self.selected_node == Some(n) {
                painter.circle_stroke(
                    dot,
                    6.0,
                    egui::Stroke::new(2.0, egui::Color32::from_rgb(20, 20, 20)),
                );
            }
        }
        // the layout check: a ring for each placed finding (red error, orange warning,
        // blue info); the text shows when the pointer is near
        let hover = response.hover_pos();
        let click = if response.clicked() {
            response.interact_pointer_pos()
        } else {
            None
        };
        if self.show_conflicts {
            let stroke = egui::Stroke::new(
                1.5,
                egui::Color32::from_rgba_unmultiplied(200, 40, 160, 160),
            );
            for c in self.conflicts.iter().filter(|c| c.map == map) {
                painter.line_segment([at(c.from.0, c.from.1), at(c.to.0, c.to.1)], stroke);
            }
        }
        let shown = |l: Level| match l {
            Level::Error => self.show_levels[0],
            Level::Warning => self.show_levels[1],
            Level::Info => self.show_levels[2],
        };
        let mut tip: Option<&Mark> = None;
        let mut clicked_finding: Option<usize> = None;
        for m in self.marks.iter().filter(|m| m.map == map && shown(m.level)) {
            let ring = at(m.x, m.y);
            let colour = match m.level {
                Level::Error => egui::Color32::from_rgb(220, 30, 30),
                Level::Warning => egui::Color32::from_rgb(240, 150, 0),
                Level::Info => egui::Color32::from_rgb(60, 120, 220),
            };
            // the selected finding's places are drawn bigger and thicker
            if self.selected_finding == Some(m.finding) {
                painter.circle_stroke(ring, 10.0, egui::Stroke::new(4.0, colour));
            } else {
                painter.circle_stroke(ring, 7.0, egui::Stroke::new(2.0, colour));
            }
            if hover.is_some_and(|h| h.distance(ring) < 9.0) {
                tip = Some(m);
            }
            if click.is_some_and(|c| c.distance(ring) < 9.0) {
                clicked_finding = Some(m.finding);
            }
        }
        let pixel = |pos: egui::Pos2| {
            let p = (pos - rect.min) * ppp;
            (p.x, p.y)
        };
        if let Some(m) = tip {
            response.clone().on_hover_text(&m.text);
        } else if let Some(text) = hover
            .and_then(|hp| pick_node(&layout.nodes, map, &view, pixel(hp)))
            .map(|n| node_tooltip(layout, &self.station_kinds, n))
        {
            response.clone().on_hover_text(text);
        }
        if click.is_some() {
            self.selected_finding = clicked_finding;
        }
        // a click that misses every ring picks the robot under it; without one, the node
        // under it; else nothing
        if self.selected_finding.is_none()
            && let Some(pos) = click
        {
            match pick_robot(&snapshot.robots, map, &view, pixel(pos)) {
                Some(i) => {
                    self.selected = Some(snapshot.robots[i].id.clone());
                    self.selected_node = None;
                }
                None => {
                    self.selected = None;
                    self.selected_node =
                        pick_node(&self.recording.layout.nodes, map, &view, pixel(pos));
                }
            }
        }
    }
}
