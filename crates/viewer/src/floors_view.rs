//! The "All floors" view: one picture per floor, side by side in a grid, with the same
//! overlays and picking as a single floor (see `overlays`). Zoom is in the single floor
//! view only.

use botsim_export::{Renderer, View};
use botsim_record::SnapshotLine;
use botsim_viewer::floor_grid;
use eframe::egui;

use super::{Shown, ViewerApp, overlays::Picture};

/// The picture of one floor in the grid.
pub(super) struct Tile {
    renderer: Renderer,
    view: View,
    texture: Option<egui::TextureHandle>,
    shown: Option<Shown>,
}

/// Room left between the floors, pixels.
const GAP: u32 = 4;

impl ViewerApp {
    /// Show `floor` alone, or all floors (`None`). The pictures are made again, and the
    /// zoom and the selected node (they belong to one floor) are dropped.
    pub(super) fn show_floor(&mut self, floor: Option<usize>) {
        self.all_floors = floor.is_none();
        self.map = floor.unwrap_or(self.map);
        self.renderer = None;
        self.shown = None;
        self.camera = None;
        self.selected_node = None;
        self.tiles.clear();
    }

    /// Draw every floor into the area that is left of the window.
    pub(super) fn all_floors_picture(
        &mut self,
        ui: &mut egui::Ui,
        snapshot: &SnapshotLine,
        time: f64,
    ) {
        let ppp = ui.ctx().pixels_per_point();
        let area = ui.available_rect_before_wrap();
        let size = (area.width() * ppp, area.height() * ppp);
        let layout = &self.recording.layout;
        let floors = layout.maps.len();
        // the largest width and height of any floor, to choose the grid
        let extent = (0..floors)
            .filter_map(|map| View::content_bounds(layout, map))
            .fold((1.0f64, 1.0f64), |e, b| {
                (e.0.max(b.2 - b.0), e.1.max(b.3 - b.1))
            });
        let (columns, rows) = floor_grid(floors, (f64::from(size.0), f64::from(size.1)), extent);
        let width = ((size.0 as u32 / columns as u32).saturating_sub(GAP)).max(1);
        let height = ((size.1 as u32 / rows as u32).saturating_sub(GAP)).max(1);

        let fits = self.tiles.len() == floors
            && self.tiles.iter().all(|t| {
                t.as_ref()
                    .is_none_or(|t| (t.view.width, t.view.height) == (width, height))
            });
        if !fits {
            self.tiles = (0..floors)
                .map(|map| {
                    let view = View::fit(layout, map, width, height).ok()?;
                    // one clock is enough: on the first floor
                    let mut renderer = Renderer::with_view(layout, map, view)
                        .ok()?
                        .with_digital_clock(map == 0);
                    renderer.set_obstacles(&self.recording.obstacles);
                    renderer.set_people(self.recording.people.clone());
                    Some(Tile {
                        renderer,
                        view,
                        texture: None,
                        shown: None,
                    })
                })
                .collect();
        }

        // taken out while they are drawn, as the overlays change the app
        let mut tiles = std::mem::take(&mut self.tiles);
        for (map, tile) in tiles.iter_mut().enumerate() {
            let corner = egui::vec2(
                (map % columns) as f32 * (width + GAP) as f32,
                (map / columns) as f32 * (height + GAP) as f32,
            ) / ppp;
            let rect = egui::Rect::from_min_size(
                area.min + corner,
                egui::vec2(width as f32, height as f32) / ppp,
            );
            let id = ui.make_persistent_id(("floor", map));
            let response = ui.interact(rect, id, egui::Sense::click());
            if let Some(tile) = tile {
                tile.renderer.set_waits(self.show_waits);
                tile.renderer.set_held(self.show_held);
                tile.renderer.set_blocking(self.show_blocking);
                tile.renderer.set_zones(self.show_zones);
                tile.renderer.set_corridors(self.show_corridors);
                tile.renderer.set_roads(self.roads);
                let wanted = (
                    time,
                    tile.view,
                    self.selected.clone(),
                    self.show_waits,
                    self.show_held,
                    self.show_blocking,
                    self.show_zones,
                    self.show_corridors,
                    self.roads,
                );
                if tile.shown.as_ref() != Some(&wanted) {
                    let pixmap = tile
                        .renderer
                        .frame_selected(snapshot, self.selected.as_deref());
                    let image = egui::ColorImage::from_rgba_unmultiplied(
                        [width as usize, height as usize],
                        pixmap.data(),
                    );
                    match &mut tile.texture {
                        Some(texture) => texture.set(image, egui::TextureOptions::NEAREST),
                        None => {
                            tile.texture = Some(ui.ctx().load_texture(
                                format!("floor {map}"),
                                image,
                                egui::TextureOptions::NEAREST,
                            ));
                        }
                    }
                    tile.shown = Some(wanted);
                }
                if let Some(texture) = &tile.texture {
                    egui::Image::new(texture)
                        .fit_to_exact_size(rect.size())
                        .paint_at(ui, rect);
                }
                let picture = Picture {
                    map,
                    view: tile.view,
                    rect,
                };
                self.overlays(ui, &response, &picture, snapshot);
            }
            let painter = ui.painter_at(rect);
            painter.rect_stroke(
                rect,
                0.0,
                egui::Stroke::new(1.0, egui::Color32::from_gray(170)),
                egui::StrokeKind::Inside,
            );
            painter.text(
                rect.center_top() + egui::vec2(0.0, 4.0),
                egui::Align2::CENTER_TOP,
                &self.recording.layout.maps[map],
                egui::FontId::proportional(16.0),
                egui::Color32::from_gray(40),
            );
        }
        self.tiles = tiles;
    }
}
