use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

use eframe::egui::{self, Align, Color32, Layout, Pos2, Rect, Sense, Stroke, Vec2};
use ogaca_ui_core::{
    densify_route, distance_m, service_definitions, GpsPoint, RouteGraph, ServiceLanguage,
    ServiceManager, ServiceState,
};

const BACKGROUND: Color32 = Color32::from_rgb(30, 30, 30);
const PANEL: Color32 = Color32::from_rgb(43, 43, 43);
const PANEL_ALT: Color32 = Color32::from_rgb(36, 39, 43);
const MUTED: Color32 = Color32::from_rgb(154, 154, 154);
const GREEN: Color32 = Color32::from_rgb(63, 185, 80);
const BLUE: Color32 = Color32::from_rgb(56, 139, 253);
const ORANGE: Color32 = Color32::from_rgb(210, 153, 34);

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(Vec2::new(1440.0, 900.0))
            .with_min_inner_size(Vec2::new(900.0, 600.0)),
        ..Default::default()
    };
    eframe::run_native(
        "OGACA · Araç Kontrol Merkezi",
        options,
        Box::new(|creation_context| Box::new(OperatorApp::new(creation_context))),
    )
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Page {
    Dashboard,
    Map,
    Cameras,
    Services,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum MapKind {
    Gebze,
    Zonguldak,
    Recorded,
}

impl MapKind {
    fn label(self) -> &'static str {
        match self {
            Self::Gebze => "GEBZE",
            Self::Zonguldak => "ZONGULDAK",
            Self::Recorded => "KAYIT",
        }
    }

    fn file_name(self) -> &'static str {
        match self {
            Self::Gebze => "gebze.csv",
            Self::Zonguldak => "rotalar/--rota--zongudak.csv",
            Self::Recorded => "gps_log.csv",
        }
    }
}

struct CameraPreview {
    label: &'static str,
    relative_path: &'static str,
    modified_at: Option<SystemTime>,
    texture: Option<egui::TextureHandle>,
    message: String,
}

struct RosTelemetry {
    modified_at: Option<SystemTime>,
    gps: Option<[f64; 3]>,
    heading_deg: Option<f64>,
    nav_state: String,
    safety_state: String,
    safety_stop: bool,
    stable_route: Vec<[f64; 2]>,
    escape_route: Vec<[f64; 2]>,
}

impl Default for RosTelemetry {
    fn default() -> Self {
        Self {
            modified_at: None,
            gps: None,
            heading_deg: None,
            nav_state: "ROS verisi bekleniyor".to_owned(),
            safety_state: "VERI_YOK".to_owned(),
            safety_stop: true,
            stable_route: Vec::new(),
            escape_route: Vec::new(),
        }
    }
}

impl RosTelemetry {
    fn refresh(&mut self, path: &Path) {
        let modified_at = path.metadata().and_then(|metadata| metadata.modified()).ok();
        if modified_at == self.modified_at { return; }
        self.modified_at = modified_at;
        self.gps = None;
        self.heading_deg = None;
        self.nav_state = "ROS verisi bekleniyor".to_owned();
        self.safety_state = "VERI_YOK".to_owned();
        self.safety_stop = true;
        self.stable_route.clear();
        self.escape_route.clear();
        let Ok(contents) = std::fs::read_to_string(path) else { return; };
        for line in contents.lines() {
            let mut fields = line.split(',');
            match fields.next() {
                Some("M") => {
                    let has_gps = fields.next().and_then(|v| v.parse::<bool>().ok()).unwrap_or(false);
                    let lat = fields.next().and_then(|v| v.parse::<f64>().ok());
                    let lon = fields.next().and_then(|v| v.parse::<f64>().ok());
                    let alt = fields.next().and_then(|v| v.parse::<f64>().ok());
                    let heading = fields.next().and_then(|v| v.parse::<f64>().ok());
                    self.nav_state = fields.next().unwrap_or("BILINMIYOR").to_owned();
                    self.safety_state = fields.next().unwrap_or("VERI_YOK").to_owned();
                    self.safety_stop = fields.next().and_then(|v| v.parse::<bool>().ok()).unwrap_or(true);
                    if has_gps {
                        if let (Some(lat), Some(lon), Some(alt)) = (lat, lon, alt) {
                            if lat.is_finite() && lon.is_finite() && alt.is_finite() { self.gps = Some([lat,lon,alt]); }
                        }
                    }
                    self.heading_deg = heading.filter(|value| value.is_finite() && *value >= 0.0);
                }
                Some("S") | Some("E") => {
                    let route = if line.starts_with("S,") { &mut self.stable_route } else { &mut self.escape_route };
                    if let (Some(lat), Some(lon)) = (
                        fields.next().and_then(|v| v.parse::<f64>().ok()),
                        fields.next().and_then(|v| v.parse::<f64>().ok()),
                    ) {
                        if lat.is_finite() && lon.is_finite() { route.push([lat,lon]); }
                    }
                }
                _ => {}
            }
        }
    }
}

impl CameraPreview {
    fn new(label: &'static str, relative_path: &'static str) -> Self {
        Self {
            label,
            relative_path,
            modified_at: None,
            texture: None,
            message: "Görüntü bekleniyor".to_owned(),
        }
    }

    fn refresh(&mut self, context: &egui::Context, project_root: &Path) {
        let path = project_root.join(self.relative_path);
        let modified_at = path.metadata().and_then(|metadata| metadata.modified()).ok();
        if modified_at == self.modified_at {
            return;
        }
        self.modified_at = modified_at;
        let Some(modified_at) = modified_at else {
            self.texture = None;
            self.message = "Kamera görüntüsü henüz yazılmadı".to_owned();
            return;
        };

        match image::open(&path) {
            Ok(image) => {
                let image = image.to_rgba8();
                let size = [image.width() as usize, image.height() as usize];
                let pixels = image.into_raw();
                self.texture = Some(context.load_texture(
                    self.label,
                    egui::ColorImage::from_rgba_unmultiplied(size, &pixels),
                    egui::TextureOptions::LINEAR,
                ));
                self.message = format!("Güncelleme: {}", format_clock(modified_at));
            }
            Err(error) => {
                self.texture = None;
                self.message = format!("Görüntü okunamadı: {error}");
            }
        }
    }

    fn show(&mut self, ui: &mut egui::Ui, context: &egui::Context, project_root: &Path) {
        self.refresh(context, project_root);
        egui::Frame::group(ui.style())
            .fill(PANEL)
            .show(ui, |ui| {
                ui.vertical(|ui| {
                    ui.heading(self.label);
                    let available = ui.available_width().min(420.0);
                    let size = Vec2::new(available, available * 9.0 / 16.0);
                    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
                    if let Some(texture) = &self.texture {
                        ui.painter().image(
                            texture.id(),
                            rect,
                            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                            Color32::WHITE,
                        );
                    } else {
                        ui.painter().rect_filled(rect, 4.0, PANEL_ALT);
                        ui.painter().text(
                            rect.center(),
                            egui::Align2::CENTER_CENTER,
                            "Görüntü yok",
                            egui::FontId::proportional(16.0),
                            MUTED,
                        );
                    }
                    ui.small(&self.message);
                });
            });
    }
}

struct OperatorApp {
    project_root: PathBuf,
    page: Page,
    map_kind: MapKind,
    map_points: Vec<[f64; 2]>,
    route_roads: Vec<Vec<[f64; 2]>>,
    nearby_route_roads: Vec<Vec<[f64; 2]>>,
    all_route_roads: Vec<Vec<[f64; 2]>>,
    all_routes_visible: bool,
    route_graph: Option<RouteGraph>,
    checkpoints: Vec<GpsPoint>,
    planned_route: Vec<GpsPoint>,
    checkpoint_count: usize,
    route_message: String,
    confirm_route_save: bool,
    map_message: String,
    camera_previews: Vec<CameraPreview>,
    telemetry: RosTelemetry,
    service_manager: ServiceManager,
    selected_service: Option<&'static str>,
    pending_start_confirmation: Option<&'static str>,
    service_error: Option<String>,
    confirm_close: bool,
    close_after_stop: bool,
}

impl OperatorApp {
    fn new(creation_context: &eframe::CreationContext<'_>) -> Self {
        let project_root = find_project_root();
        let mut app = Self {
            project_root: project_root.clone(),
            page: Page::Dashboard,
            map_kind: MapKind::Zonguldak,
            map_points: Vec::new(),
            route_roads: Vec::new(),
            nearby_route_roads: Vec::new(),
            all_route_roads: Vec::new(),
            all_routes_visible: false,
            route_graph: None,
            checkpoints: Vec::new(),
            planned_route: Vec::new(),
            checkpoint_count: 3,
            route_message: String::new(),
            confirm_route_save: false,
            map_message: String::new(),
            camera_previews: vec![
                CameraPreview::new("ENGEL ZED", "navigation/logs/engel_zed_goruntu.jpg"),
                CameraPreview::new("ŞERİT ZED", "navigation/logs/serit_zed_goruntu.jpg"),
                CameraPreview::new("TABELA ZED", "navigation/logs/tabela_zed_goruntu.jpg"),
            ],
            telemetry: RosTelemetry::default(),
            service_manager: ServiceManager::new(project_root),
            selected_service: Some("nav2"),
            pending_start_confirmation: None,
            service_error: None,
            confirm_close: false,
            close_after_stop: false,
        };
        creation_context.egui_ctx.set_visuals(egui::Visuals::dark());
        app.load_map();
        app
    }

    fn load_map(&mut self) {
        let path = self.project_root.join("navigation").join(self.map_kind.file_name());
        self.map_points = read_route_csv(&path);
        self.map_message = if self.map_points.is_empty() {
            format!("Harita verisi yok: {}", path.display())
        } else {
            format!("{} rota noktası", self.map_points.len())
        };
        let reference = self.telemetry.gps.map(|gps| [gps[0], gps[1]]).or_else(|| {
            (!self.map_points.is_empty()).then(|| [
                self.map_points.iter().map(|point| point[0]).sum::<f64>() / self.map_points.len() as f64,
                self.map_points.iter().map(|point| point[1]).sum::<f64>() / self.map_points.len() as f64,
            ])
        });
        let (nearby_roads, all_roads, graph) = load_route_graph(&self.project_root, reference);
        self.nearby_route_roads = nearby_roads;
        self.all_route_roads = all_roads;
        self.route_roads = if self.all_routes_visible {
            self.all_route_roads.clone()
        } else {
            self.nearby_route_roads.clone()
        };
        self.route_graph = if self.map_kind == MapKind::Recorded { None } else { graph };
        self.checkpoints.clear();
        self.planned_route.clear();
        self.route_message.clear();
    }

    fn navigation(&mut self, ui: &mut egui::Ui) {
        ui.heading("OGACA");
        ui.add_space(12.0);
        for (page, title) in [
            (Page::Dashboard, "Genel Bakış"),
            (Page::Map, "Harita ve Rota"),
            (Page::Cameras, "Kamera Görüntüleri"),
            (Page::Services, "Sistem Durumu"),
        ] {
            if ui.selectable_label(self.page == page, title).clicked() {
                self.page = page;
            }
        }
        ui.with_layout(Layout::bottom_up(Align::LEFT), |ui| {
            ui.separator();
            ui.small("Rust arayüzü · geçiş aşaması");
        });
    }

    fn dashboard(&mut self, ui: &mut egui::Ui, context: &egui::Context) {
        ui.heading("Araç Kontrol Merkezi");
        ui.label("Canlı ROS 2 telemetrisi bir sonraki entegrasyon adımında bağlanacak.");
        ui.add_space(12.0);
        self.telemetry_cards(ui);
        ui.horizontal(|ui| {
            let running = self.service_manager.status("operator_telemetry")
                .map(|status| matches!(status.state, ServiceState::Running | ServiceState::Starting))
                .unwrap_or(false);
            if running {
                ui.label(egui::RichText::new("ROS telemetri köprüsü bağlı").color(GREEN));
                if ui.button("Telemetriyi durdur").clicked() { self.request_stop("operator_telemetry"); }
            } else if ui.button("ROS telemetrisini bağla").clicked() {
                self.start_service("operator_telemetry");
            }
        });
        ui.add_space(12.0);
        ui.columns(2, |columns| {
            columns[0].group(|ui| {
                ui.horizontal(|ui| {
                    ui.heading("Rota Haritası");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        self.map_selector(ui);
                    });
                });
                self.map_canvas(ui, 360.0);
                ui.small(&self.map_message);
            });
            columns[1].vertical(|ui| {
                self.camera_previews[0].show(ui, context, &self.project_root);
                ui.add_space(8.0);
                self.camera_previews[1].show(ui, context, &self.project_root);
            });
        });
    }

    fn telemetry_cards(&self, ui: &mut egui::Ui) {
        let style = ui.style().clone();
        ui.columns(4, |columns| {
            let gps = self.telemetry.gps.map(|p| format!("{:.7}, {:.7}", p[0], p[1])).unwrap_or_else(|| "GPS bekleniyor".to_owned());
            let heading = self.telemetry.heading_deg.map(|v| format!("{v:.1}°")).unwrap_or_else(|| "Yön bekleniyor".to_owned());
            let safety = format!("{} · {}", self.telemetry.safety_state, if self.telemetry.safety_stop { "DUR" } else { "AÇIK" });
            for (index, (title, value)) in [
                ("GPS KONUMU", gps),
                ("GPS / IMU", heading),
                ("NAV2", self.telemetry.nav_state.clone()),
                ("ENGEL KAPISI", safety),
            ]
            .into_iter()
            .enumerate()
            {
                let column = &mut columns[index];
                egui::Frame::group(&style)
                    .fill(PANEL)
                    .show(column, |ui| {
                        ui.label(egui::RichText::new(title).color(MUTED).strong());
                        ui.add_space(5.0);
                        ui.label(value);
                    });
            }
        });
    }

    fn map_selector(&mut self, ui: &mut egui::Ui) {
        for kind in [MapKind::Gebze, MapKind::Zonguldak, MapKind::Recorded] {
            if ui
                .selectable_label(self.map_kind == kind, kind.label())
                .clicked()
            {
                self.map_kind = kind;
                self.load_map();
            }
        }
    }

    fn map_page(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Harita ve Rota");
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let button_label = if self.all_routes_visible {
                    "Yakın rotalara dön"
                } else {
                    "Bütün rotaları göster"
                };
                if ui.button(button_label).clicked() {
                    self.all_routes_visible = !self.all_routes_visible;
                    self.route_roads = if self.all_routes_visible {
                        self.all_route_roads.clone()
                    } else {
                        self.nearby_route_roads.clone()
                    };
                    self.map_message = format!(
                        "{} rota katmanı gösteriliyor",
                        self.route_roads.len()
                    );
                }
                self.map_selector(ui);
            });
        });
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            ui.label("Ara nokta:");
            ui.add(egui::DragValue::new(&mut self.checkpoint_count).clamp_range(0..=20));
            if ui.button("Seçimi temizle").clicked() { self.checkpoints.clear(); self.planned_route.clear(); }
            if ui.button("Geri al").clicked() { self.checkpoints.pop(); self.planned_route.clear(); }
            if ui.button("A* hesapla").clicked() { self.calculate_route(); }
            if !self.planned_route.is_empty() && ui.button("gps_log.csv olarak kaydet").clicked() { self.confirm_route_save = true; }
        });
        ui.label(format!("Sırayla başlangıç + {} ara nokta + bitiş seçin (toplam {}). Haritaya tıklayın; seçim yol çizgisine en fazla 40 m uzaktan yakalanır.", self.checkpoint_count, self.checkpoint_count + 2));
        if !self.route_message.is_empty() { ui.label(&self.route_message); }
        let map_height = ui.available_height() - 24.0;
        self.map_canvas(ui, map_height);
        ui.small(&self.map_message);
    }

    fn map_canvas(&mut self, ui: &mut egui::Ui, requested_height: f32) {
        let height = requested_height.max(180.0).min(ui.available_height());
        let (rect, response) = ui.allocate_exact_size(
            Vec2::new(ui.available_width(), height),
            Sense::click(),
        );
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 5.0, Color32::from_rgb(16, 19, 23));
        draw_map_grid(&painter, rect);
        let static_count = self.map_points.len();
        let stable_start = static_count;
        let mut all_points = self.map_points.clone();
        let mut road_ranges = Vec::new();
        for road in &self.route_roads {
            let start = all_points.len();
            all_points.extend(road.iter().copied());
            road_ranges.push((start, all_points.len()));
        }
        all_points.extend(self.telemetry.stable_route.iter().copied());
        let stable_end = all_points.len();
        let escape_start = stable_end;
        all_points.extend(self.telemetry.escape_route.iter().copied());
        let escape_end = all_points.len();
        let current_index = self.telemetry.gps.map(|gps| {
            let index = all_points.len();
            all_points.push([gps[0], gps[1]]);
            index
        });
        all_points.extend(self.planned_route.iter().map(|p| [p.latitude_deg, p.longitude_deg]));
        let planned_end = all_points.len();
        let planned_start = planned_end.saturating_sub(self.planned_route.len());
        if all_points.len() < 2 {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Bu haritada çizilecek rota yok",
                egui::FontId::proportional(16.0),
                MUTED,
            );
            return;
        }

        let projected = project_points(&all_points, rect.shrink(24.0));
        let draw_route = |start: usize, end: usize, color: Color32, width: f32| {
            if end.saturating_sub(start) < 2 { return; }
            for segment in projected[start..end].windows(2) {
                painter.line_segment([segment[0], segment[1]], Stroke::new(width, color));
            }
        };
        draw_route(0, static_count, BLUE, 2.0);
        for (start, end) in road_ranges { draw_route(start, end, Color32::from_rgb(75, 96, 122), 1.0); }
        draw_route(stable_start, stable_end, Color32::from_rgb(90, 190, 255), 3.0);
        draw_route(escape_start, escape_end, ORANGE, 3.0);
        draw_route(planned_start, planned_end, Color32::from_rgb(255, 230, 80), 3.5);
        if static_count >= 2 {
            painter.circle_filled(projected[0], 5.0, GREEN);
            painter.circle_filled(projected[static_count - 1], 5.0, ORANGE);
        }
        if let Some(index) = current_index {
            painter.circle_filled(projected[index], 6.0, Color32::from_rgb(255, 85, 112));
            painter.circle_stroke(projected[index], 8.0, Stroke::new(1.0, Color32::WHITE));
        }
        for (index, point) in self.checkpoints.iter().enumerate() {
            let closest = self.map_points.iter().enumerate().min_by(|(_, a), (_, b)| {
                let da = (a[0]-point.latitude_deg).powi(2) + (a[1]-point.longitude_deg).powi(2);
                let db = (b[0]-point.latitude_deg).powi(2) + (b[1]-point.longitude_deg).powi(2);
                da.total_cmp(&db)
            }).map(|(i, _)| i);
            if let Some(i) = closest { painter.circle_filled(projected[i], 5.0, Color32::YELLOW); painter.text(projected[i] + Vec2::new(7.0, -7.0), egui::Align2::LEFT_TOP, (index+1).to_string(), egui::FontId::proportional(12.0), Color32::WHITE); }
        }
        if response.clicked() && self.page == Page::Map {
            if let Some(position) = response.interact_pointer_pos() {
                if let Some(point) = unproject_point(position, rect.shrink(24.0), &all_points) {
                    if self.checkpoints.len() < self.checkpoint_count + 2 {
                        let candidate = GpsPoint::new(point[0], point[1]);
                        if let (Some(graph), Ok(candidate)) = (&self.route_graph, candidate) {
                            if let Some(snapped) = graph.nearest(candidate, 40.0) { self.checkpoints.push(snapped); self.planned_route.clear(); self.route_message = format!("{}/{} kontrol noktası seçildi", self.checkpoints.len(), self.checkpoint_count + 2); }
                            else { self.route_message = "Tıklanan yer kayıtlı yollardan 40 m uzakta".to_owned(); }
                        }
                    }
                }
            }
        }
    }

    fn cameras_page(&mut self, ui: &mut egui::Ui, context: &egui::Context) {
        ui.heading("ZED Kamera Görüntüleri");
        ui.label("Bu ekran yalnızca mevcut görüntü dosyalarını okur; kameraları açmaz.");
        ui.add_space(12.0);
        ui.columns(2, |columns| {
            for (index, preview) in self.camera_previews.iter_mut().enumerate() {
                preview.show(&mut columns[index % 2], context, &self.project_root);
            }
        });
    }

    fn services_page(&mut self, ui: &mut egui::Ui) {
        ui.heading("Sistem Durumu");
        ui.label("RoboSense sürücüsü, ROS 2 düğümleri ve Nav2 mevcut ROS 2 dağıtımında kalıyor.");
        ui.label("Engelden kaçınma, Nav2 ve güvenlik kapısı zinciri bu Rust UI geçişinde değiştirilmedi.");
        ui.label("Arayüz: Rust · aşağıdaki yüzdeler aktif servis düğmelerinin sayısına göredir, CPU kullanımı değildir.");
        ui.add_space(12.0);
        let statuses = self.service_manager.statuses();
        let active_services = statuses
            .iter()
            .filter(|status| matches!(status.state, ServiceState::Running | ServiceState::Starting))
            .collect::<Vec<_>>();
        let mut language_counts = [(ServiceLanguage::Rust, 0usize); 4];
        language_counts[0].0 = ServiceLanguage::Rust;
        language_counts[1].0 = ServiceLanguage::Cpp;
        language_counts[2].0 = ServiceLanguage::Python;
        language_counts[3].0 = ServiceLanguage::Mixed;
        for status in &active_services {
            if let Some((_, count)) = language_counts
                .iter_mut()
                .find(|(language, _)| *language == status.definition.language_group)
            {
                *count += 1;
            }
        }
        egui::Frame::group(ui.style()).fill(PANEL).show(ui, |ui| {
            ui.label(format!(
                "Şu an çalışan servis: {} · arayüz Rust olarak çalışıyor",
                active_services.len()
            ));
            ui.horizontal_wrapped(|ui| {
                for (language, count) in language_counts {
                    let percent = if active_services.is_empty() {
                        0
                    } else {
                        count * 100 / active_services.len()
                    };
                    ui.label(format!("{}: {percent}% ({count})", language.label()));
                }
            });
        });
        ui.add_space(8.0);
        for definition in service_definitions() {
            let status = self.service_manager.status(definition.id);
            let state = status.as_ref().map(|status| status.state).unwrap_or(ServiceState::Stopped);
            let state_color = match state {
                ServiceState::Stopped => MUTED,
                ServiceState::Starting | ServiceState::Stopping => ORANGE,
                ServiceState::Running => GREEN,
                ServiceState::Failed => Color32::from_rgb(248, 81, 73),
            };
            egui::Frame::group(ui.style()).fill(PANEL).show(ui, |ui| {
                    ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        if ui.selectable_label(self.selected_service == Some(definition.id), definition.name).clicked() {
                            self.selected_service = Some(definition.id);
                        }
                        ui.small(definition.description);
                        ui.small(format!("Dil: {}", definition.language));
                        if let Some(error) = status.as_ref().and_then(|status| status.error.as_ref()) {
                            ui.small(egui::RichText::new(error).color(Color32::from_rgb(248, 81, 73)));
                        }
                    });
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(egui::RichText::new(state.label()).color(state_color));
                        if matches!(state, ServiceState::Running | ServiceState::Starting) {
                            if ui.button("Durdur").clicked() {
                                self.request_stop(definition.id);
                            }
                        } else if state == ServiceState::Stopped || state == ServiceState::Failed {
                            if ui.button("Başlat").clicked() {
                                if definition.requires_confirmation {
                                    self.pending_start_confirmation = Some(definition.id);
                                } else {
                                    self.start_service(definition.id);
                                }
                            }
                        }
                    });
                });
            });
            ui.add_space(6.0);
        }
        ui.add_space(8.0);
        if let Some(service_id) = self.selected_service {
            let selected = service_definitions().iter().find(|definition| definition.id == service_id);
            if let Some(definition) = selected {
                ui.separator();
                ui.heading(format!("Çalışma günlüğü · {}", definition.name));
                let mut log = self.service_manager.logs(service_id, 500).unwrap_or_else(|| "Henüz günlük kaydı yok".to_owned());
                egui::ScrollArea::vertical().max_height(300.0).show(ui, |ui| {
                    ui.add(egui::TextEdit::multiline(&mut log)
                        .font(egui::TextStyle::Monospace)
                        .desired_rows(12)
                        .desired_width(f32::INFINITY)
                        .interactive(false));
                });
            }
        }
        if let Some(error) = &self.service_error {
            ui.colored_label(Color32::from_rgb(248, 81, 73), error);
        }
    }

    fn start_service(&mut self, service_id: &'static str) {
        self.service_error = self.service_manager.start(service_id).err();
    }

    fn request_stop(&mut self, service_id: &'static str) {
        self.service_error = self.service_manager.stop(service_id).err();
    }

    fn calculate_route(&mut self) {
        if self.checkpoints.len() != self.checkpoint_count + 2 { self.route_message = format!("{} kontrol noktası seçilmeli", self.checkpoint_count + 2); return; }
        let Some(graph) = &self.route_graph else { self.route_message = "Seçili harita için yol grafiği yok".to_owned(); return; };
        match graph.sequential_path(&self.checkpoints).and_then(|route| densify_route(&route, 0.5).ok()) {
            Some(route) if !route.is_empty() => { self.route_message = format!("A* rotası hazır: {} nokta", route.len()); self.planned_route = route; }
            _ => self.route_message = "Noktalar arasında yol bağlantısı bulunamadı".to_owned(),
        }
    }

    fn save_planned_route(&mut self) {
        let target = self.project_root.join("navigation/gps_log.csv");
        let temporary = target.with_extension("csv.tmp");
        let result = (|| -> std::io::Result<()> {
            use std::io::Write;
            let mut file = std::fs::File::create(&temporary)?;
            let timestamp = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH).unwrap_or_default().as_secs_f64();
            writeln!(file, "timestamp,lat,lon,alt_m,heading")?;
            for point in &self.planned_route { writeln!(file, "{timestamp:.2},{:.7},{:.7},0.00,0.00", point.latitude_deg, point.longitude_deg)?; }
            file.sync_all()?;
            std::fs::rename(&temporary, &target)
        })();
        self.route_message = match result { Ok(()) => format!("{} noktayı kaydettim: {}", self.planned_route.len(), target.display()), Err(error) => format!("Rota kaydedilemedi: {error}") };
        self.confirm_route_save = false;
    }

    fn confirmation_windows(&mut self, context: &egui::Context) {
        if self.confirm_route_save {
            let mut save = false; let mut cancel = false;
            egui::Window::new("Sürüş rotasını kaydet").collapsible(false).resizable(false).show(context, |ui| {
                ui.label(format!("{} A* noktası navigation/gps_log.csv dosyasının üzerine yazılacak. Bu rota GPS sürüşünde kullanılabilir.", self.planned_route.len()));
                ui.horizontal(|ui| { save = ui.button("Rotayı kaydet").clicked(); cancel = ui.button("Vazgeç").clicked(); });
            });
            if save { self.save_planned_route(); } else if cancel { self.confirm_route_save = false; }
        }
        if let Some(service_id) = self.pending_start_confirmation {
            let definition = service_definitions()
                .iter()
                .find(|definition| definition.id == service_id)
                .copied();
            if let Some(definition) = definition {
                let mut confirm = false;
                let mut cancel = false;
                egui::Window::new("Sürüş onayı")
                    .collapsible(false)
                    .resizable(false)
                    .show(context, |ui| {
                        ui.label("Bu işlem aracı hareket ettirebilir.");
                        ui.label("Doğru rota, araç konumu ve güvenli test alanını kontrol edin.");
                        ui.add_space(8.0);
                        ui.horizontal(|ui| {
                            confirm = ui.button("GPS sürüşünü başlat").clicked();
                            cancel = ui.button("Vazgeç").clicked();
                        });
                    });
                if confirm {
                    self.pending_start_confirmation = None;
                    self.start_service(definition.id);
                } else if cancel {
                    self.pending_start_confirmation = None;
                }
            }
        }

        if self.confirm_close {
            let mut stop_and_close = false;
            let mut cancel = false;
            egui::Window::new("Çalışan servisler")
                .collapsible(false)
                .resizable(false)
                .show(context, |ui| {
                    ui.label("Arayüz kapanırken çalışan servisler de durdurulsun mu?");
                    ui.horizontal(|ui| {
                        stop_and_close = ui.button("Durdur ve çık").clicked();
                        cancel = ui.button("Vazgeç").clicked();
                    });
                });
            if stop_and_close {
                self.service_manager.stop_all();
                self.close_after_stop = true;
                self.confirm_close = false;
            } else if cancel {
                self.confirm_close = false;
            }
        }
    }
}

impl eframe::App for OperatorApp {
    fn update(&mut self, context: &egui::Context, _frame: &mut eframe::Frame) {
        context.request_repaint_after(Duration::from_millis(300));
        self.service_manager.refresh();
        self.telemetry.refresh(&self.project_root.join("operator_ui").join("ros_telemetry.csv"));
        if context.input(|input| input.viewport().close_requested())
            && !self.close_after_stop
            && self.service_manager.has_active_services()
        {
            context.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.confirm_close = true;
        }
        egui::TopBottomPanel::top("top_bar")
            .frame(egui::Frame::none().fill(PANEL))
            .show(context, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("OGACA").size(20.0).strong());
                    ui.separator();
                    ui.label("Operatör Arayüzü");
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(egui::RichText::new("ROS 2 / Nav2 korunuyor").color(GREEN));
                    });
                });
            });

        egui::SidePanel::left("navigation")
            .resizable(false)
            .default_width(190.0)
            .frame(egui::Frame::none().fill(BACKGROUND))
            .show(context, |ui| self.navigation(ui));

        egui::CentralPanel::default()
            .frame(egui::Frame::none().fill(BACKGROUND).inner_margin(12.0))
            .show(context, |ui| match self.page {
                Page::Dashboard => self.dashboard(ui, context),
                Page::Map => self.map_page(ui),
                Page::Cameras => self.cameras_page(ui, context),
                Page::Services => self.services_page(ui),
            });
        self.confirmation_windows(context);
        if self.close_after_stop && self.service_manager.all_stopped() {
            context.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }
}

fn find_project_root() -> PathBuf {
    if let Some(root) = std::env::var_os("OGACA_ROOT") {
        return PathBuf::from(root);
    }
    let current = std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    if let Some(root) = current.ancestors().find(|path| path.join("navigation").is_dir()) {
        return root.to_path_buf();
    }
    let executable = std::env::current_exe().unwrap_or(current);
    executable
        .ancestors()
        .find(|path| path.join("navigation").is_dir())
        .unwrap_or(Path::new("."))
        .to_path_buf()
}

fn read_route_csv(path: &Path) -> Vec<[f64; 2]> {
    let Ok(contents) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    let delimiter = if contents.lines().next().unwrap_or_default().matches('\t').count()
        > contents.lines().next().unwrap_or_default().matches(',').count()
    {
        '\t'
    } else {
        ','
    };
    contents
        .lines()
        .skip(1)
        .filter_map(|line| {
            let fields = line.split(delimiter).collect::<Vec<_>>();
            let (latitude, longitude) = if fields.len() >= 5 {
                (fields.get(1)?, fields.get(2)?)
            } else {
                (fields.first()?, fields.get(1)?)
            };
            let latitude = latitude.trim().parse::<f64>().ok()?;
            let longitude = longitude.trim().parse::<f64>().ok()?;
            if latitude.abs() < 1.0 || longitude.abs() < 1.0 {
                return None;
            }
            Some([latitude, longitude])
        })
        .collect()
}

fn load_route_graph(
    project_root: &Path,
    reference: Option<[f64; 2]>,
) -> (Vec<Vec<[f64; 2]>>, Vec<Vec<[f64; 2]>>, Option<RouteGraph>) {
    let Ok(entries) = std::fs::read_dir(project_root.join("navigation/rotalar")) else {
        return (Vec::new(), Vec::new(), None);
    };
    let mut all_roads = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let name = path.file_name().and_then(|name| name.to_str()).unwrap_or_default();
        if path.extension().and_then(|extension| extension.to_str()) != Some("csv")
            || !name.starts_with("--rota--")
        {
            continue;
        }
        let points = read_route_csv(&path);
        if points.len() >= 2 {
            all_roads.push(points);
        }
    }
    all_roads.sort_by(|a, b| {
        a.first()
            .map(|point| (point[0], point[1]))
            .partial_cmp(&b.first().map(|point| (point[0], point[1])))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let roads = all_roads
        .iter()
        .filter(|points| {
            let center = [
                points.iter().map(|point| point[0]).sum::<f64>() / points.len() as f64,
                points.iter().map(|point| point[1]).sum::<f64>() / points.len() as f64,
            ];
            reference
                .map(|reference| {
                    let (Ok(a), Ok(b)) = (
                        GpsPoint::new(center[0], center[1]),
                        GpsPoint::new(reference[0], reference[1]),
                    ) else {
                        return false;
                    };
                    distance_m(a, b) <= 30_000.0
                })
                .unwrap_or(true)
        })
        .cloned()
        .collect::<Vec<_>>();
    let graph_roads = roads.iter().map(|road| road.iter().filter_map(|point| GpsPoint::new(point[0], point[1]).ok()).collect()).collect::<Vec<Vec<GpsPoint>>>();
    let graph = RouteGraph::new(&graph_roads, 4.0).ok().filter(|graph| graph.node_count() > 1);
    (roads, all_roads, graph)
}

fn unproject_point(position: Pos2, rect: Rect, points: &[[f64; 2]]) -> Option<[f64; 2]> {
    if points.is_empty() || rect.width() <= 0.0 || rect.height() <= 0.0 { return None; }
    let mean_latitude = points.iter().map(|point| point[0]).sum::<f64>() / points.len() as f64;
    let longitude_scale = 111_320.0 * mean_latitude.to_radians().cos();
    let projected = points.iter().map(|point| [point[1] * longitude_scale, point[0] * 110_540.0]).collect::<Vec<_>>();
    let min_x = projected.iter().map(|point| point[0]).fold(f64::INFINITY, f64::min);
    let max_x = projected.iter().map(|point| point[0]).fold(f64::NEG_INFINITY, f64::max);
    let min_y = projected.iter().map(|point| point[1]).fold(f64::INFINITY, f64::min);
    let max_y = projected.iter().map(|point| point[1]).fold(f64::NEG_INFINITY, f64::max);
    let world_width = (max_x-min_x).max(1.0); let world_height = (max_y-min_y).max(1.0);
    let scale = (rect.width() as f64/world_width).min(rect.height() as f64/world_height);
    let drawn_width = world_width*scale; let drawn_height = world_height*scale;
    let offset_x = rect.left() as f64 + (rect.width() as f64-drawn_width)/2.0;
    let offset_y = rect.top() as f64 + (rect.height() as f64-drawn_height)/2.0;
    let x = min_x + (position.x as f64-offset_x)/scale;
    let y = min_y + (drawn_height-(position.y as f64-offset_y))/scale;
    let point = [y/110_540.0, x/longitude_scale];
    (point[0].is_finite() && point[1].is_finite()).then_some(point)
}

fn project_points(points: &[[f64; 2]], rect: Rect) -> Vec<Pos2> {
    let mean_latitude = points.iter().map(|point| point[0]).sum::<f64>() / points.len() as f64;
    let longitude_scale = 111_320.0 * mean_latitude.to_radians().cos();
    let projected = points
        .iter()
        .map(|point| [point[1] * longitude_scale, point[0] * 110_540.0])
        .collect::<Vec<_>>();
    let min_x = projected.iter().map(|point| point[0]).fold(f64::INFINITY, f64::min);
    let max_x = projected.iter().map(|point| point[0]).fold(f64::NEG_INFINITY, f64::max);
    let min_y = projected.iter().map(|point| point[1]).fold(f64::INFINITY, f64::min);
    let max_y = projected.iter().map(|point| point[1]).fold(f64::NEG_INFINITY, f64::max);
    let world_width = (max_x - min_x).max(1.0);
    let world_height = (max_y - min_y).max(1.0);
    let scale = (rect.width() as f64 / world_width).min(rect.height() as f64 / world_height);
    let drawn_width = world_width * scale;
    let drawn_height = world_height * scale;
    let offset_x = rect.left() as f64 + (rect.width() as f64 - drawn_width) / 2.0;
    let offset_y = rect.top() as f64 + (rect.height() as f64 - drawn_height) / 2.0;
    projected
        .into_iter()
        .map(|point| {
            Pos2::new(
                (offset_x + (point[0] - min_x) * scale) as f32,
                (offset_y + drawn_height - (point[1] - min_y) * scale) as f32,
            )
        })
        .collect()
}

fn draw_map_grid(painter: &egui::Painter, rect: Rect) {
    let grid_color = Color32::from_rgb(37, 43, 51);
    for fraction in [0.2, 0.4, 0.6, 0.8] {
        let x = rect.left() + rect.width() * fraction;
        let y = rect.top() + rect.height() * fraction;
        painter.line_segment(
            [Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())],
            Stroke::new(1.0, grid_color),
        );
        painter.line_segment(
            [Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)],
            Stroke::new(1.0, grid_color),
        );
    }
}

fn format_clock(time: SystemTime) -> String {
    SystemTime::now()
        .duration_since(time)
        .map(|duration| format!("{} sn önce", duration.as_secs()))
        .unwrap_or_else(|_| "şimdi".to_owned())
}
