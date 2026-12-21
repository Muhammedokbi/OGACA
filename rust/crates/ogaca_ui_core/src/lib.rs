//! Hardware-independent logic used by the future Rust operator interface.

mod route_planner;
mod ffi;
mod service_manager;
pub mod navigation_geometry;
pub mod geodesy;
pub mod gps_filter;
pub mod tcp_server;
pub mod drive_math;
pub mod safety_gate;
pub mod stable_route;
pub mod auto_avoidance;
pub mod mission;
pub mod stop_reasons;
pub mod table_events;
pub mod status_channel;
pub mod surus_birlestirme;
pub mod yon_kestirimi;
pub mod platform;

pub use route_planner::{
    distance_m, densify_route, GpsPoint, RouteGraph, RoutePlannerError,
};
pub use service_manager::{
    service_definitions, ServiceDefinition, ServiceLanguage, ServiceManager, ServiceState,
    ServiceStatus,
};
