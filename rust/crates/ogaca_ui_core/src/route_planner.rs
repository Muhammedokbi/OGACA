use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt;

const EARTH_RADIUS_M: f64 = 6_371_000.0;
const LATITUDE_METERS_PER_DEGREE: f64 = 110_540.0;
const LONGITUDE_METERS_PER_DEGREE: f64 = 111_320.0;
const POINT_KEY_SCALE: f64 = 10_000_000.0;

/// Geographic position in WGS84 decimal degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsPoint {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
}

impl GpsPoint {
    pub fn new(latitude_deg: f64, longitude_deg: f64) -> Result<Self, RoutePlannerError> {
        if !latitude_deg.is_finite()
            || !longitude_deg.is_finite()
            || !(-90.0..=90.0).contains(&latitude_deg)
            || !(-180.0..=180.0).contains(&longitude_deg)
        {
            return Err(RoutePlannerError::InvalidCoordinate {
                latitude_deg,
                longitude_deg,
            });
        }
        Ok(Self {
            latitude_deg,
            longitude_deg,
        })
    }

    fn key(self) -> PointKey {
        PointKey {
            latitude_e7: round_ties_even(self.latitude_deg * POINT_KEY_SCALE),
            longitude_e7: round_ties_even(self.longitude_deg * POINT_KEY_SCALE),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
struct PointKey {
    latitude_e7: i64,
    longitude_e7: i64,
}

impl PointKey {
    fn point(self) -> GpsPoint {
        GpsPoint {
            latitude_deg: self.latitude_e7 as f64 / POINT_KEY_SCALE,
            longitude_deg: self.longitude_e7 as f64 / POINT_KEY_SCALE,
        }
    }
}

fn round_ties_even(value: f64) -> i64 {
    let lower = value.floor();
    let fraction = value - lower;
    if fraction < 0.5 {
        lower as i64
    } else if fraction > 0.5 {
        (lower + 1.0) as i64
    } else if (lower as i64) % 2 == 0 {
        lower as i64
    } else {
        (lower + 1.0) as i64
    }
}

/// Great-circle distance in meters, matching the operator UI's Python helper.
pub fn distance_m(a: GpsPoint, b: GpsPoint) -> f64 {
    let latitude_a = a.latitude_deg.to_radians();
    let latitude_b = b.latitude_deg.to_radians();
    let latitude_delta = latitude_b - latitude_a;
    let longitude_delta = (b.longitude_deg - a.longitude_deg).to_radians();
    let haversine = (latitude_delta / 2.0).sin().powi(2)
        + latitude_a.cos() * latitude_b.cos() * (longitude_delta / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * haversine.sqrt().min(1.0).asin()
}

/// Inserts intermediate points so consecutive route points are at most the
/// requested distance apart. The first point of each input segment is emitted
/// once, matching the existing Python `siklastir_rota` behavior.
pub fn densify_route(route: &[GpsPoint], spacing_m: f64) -> Result<Vec<GpsPoint>, RoutePlannerError> {
    if route.is_empty() {
        return Ok(Vec::new());
    }
    if !spacing_m.is_finite() || spacing_m <= 0.0 {
        return Err(RoutePlannerError::InvalidSpacing { spacing_m });
    }

    let mut dense_route = vec![route[0]];
    for segment in route.windows(2) {
        let start = segment[0];
        let end = segment[1];
        let distance = distance_m(start, end);
        let segment_count = (distance / spacing_m).ceil().max(1.0) as usize;
        for step in 1..=segment_count {
            let fraction = step as f64 / segment_count as f64;
            dense_route.push(GpsPoint {
                latitude_deg: start.latitude_deg
                    + (end.latitude_deg - start.latitude_deg) * fraction,
                longitude_deg: start.longitude_deg
                    + (end.longitude_deg - start.longitude_deg) * fraction,
            });
        }
    }
    Ok(dense_route)
}

/// Undirected road graph built from ordered GPS route samples.
#[derive(Clone, Debug, Default)]
pub struct RouteGraph {
    neighbors: BTreeMap<PointKey, BTreeMap<PointKey, f64>>,
}

impl RouteGraph {
    /// Builds the road graph and joins nearby points across route CSVs.
    pub fn new(roads: &[Vec<GpsPoint>], connection_limit_m: f64) -> Result<Self, RoutePlannerError> {
        if !connection_limit_m.is_finite() || connection_limit_m < 0.0 {
            return Err(RoutePlannerError::InvalidConnectionLimit {
                connection_limit_m,
            });
        }

        let mut graph = Self::default();
        for road in roads {
            for segment in road.windows(2) {
                GpsPoint::new(segment[0].latitude_deg, segment[0].longitude_deg)?;
                GpsPoint::new(segment[1].latitude_deg, segment[1].longitude_deg)?;
                graph.add_edge(segment[0].key(), segment[1].key());
            }
        }
        graph.connect_nearby_points(connection_limit_m);
        Ok(graph)
    }

    pub fn node_count(&self) -> usize {
        self.neighbors.len()
    }

    /// Finds the closest graph node within `maximum_distance_m`.
    pub fn nearest(&self, point: GpsPoint, maximum_distance_m: f64) -> Option<GpsPoint> {
        if !maximum_distance_m.is_finite() || maximum_distance_m < 0.0 {
            return None;
        }
        let (nearest, distance) = self
            .neighbors
            .keys()
            .map(|key| (*key, distance_m(point, key.point())))
            .min_by(|(key_a, distance_a), (key_b, distance_b)| {
                distance_a
                    .total_cmp(distance_b)
                    .then_with(|| key_a.cmp(key_b))
            })?;
        (distance <= maximum_distance_m).then(|| nearest.point())
    }

    /// Snaps endpoints to the graph and returns an A* path between them.
    pub fn shortest_path(
        &self,
        start: GpsPoint,
        goal: GpsPoint,
    ) -> Option<Vec<GpsPoint>> {
        let start = self.nearest(start, 100.0)?.key();
        let goal = self.nearest(goal, 100.0)?.key();
        if start == goal {
            return Some(vec![start.point()]);
        }

        let mut open: Vec<(f64, f64, PointKey)> =
            vec![(distance_m(start.point(), goal.point()), 0.0, start)];
        let mut previous = BTreeMap::new();
        let mut cost = BTreeMap::from([(start, 0.0)]);
        let mut closed = BTreeSet::new();

        while !open.is_empty() {
            let next = open
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    a.0.total_cmp(&b.0)
                        .then_with(|| a.1.total_cmp(&b.1))
                        .then_with(|| a.2.cmp(&b.2))
                })
                .map(|(index, _)| index)?;
            let (_, current_cost, current) = open.swap_remove(next);
            if !closed.insert(current) {
                continue;
            }
            if current == goal {
                let mut path = vec![goal];
                while *path.last()? != start {
                    path.push(*previous.get(path.last()?)?);
                }
                path.reverse();
                return Some(path.into_iter().map(PointKey::point).collect());
            }

            for (neighbor, edge_length) in self.neighbors.get(&current)? {
                let new_cost = current_cost + edge_length;
                if new_cost < *cost.get(neighbor).unwrap_or(&f64::INFINITY) {
                    cost.insert(*neighbor, new_cost);
                    previous.insert(*neighbor, current);
                    open.push((
                        new_cost + distance_m(neighbor.point(), goal.point()),
                        new_cost,
                        *neighbor,
                    ));
                }
            }
        }
        None
    }

    /// Joins sequential checkpoints using separate A* paths.
    pub fn sequential_path(&self, checkpoints: &[GpsPoint]) -> Option<Vec<GpsPoint>> {
        let mut combined = Vec::new();
        for pair in checkpoints.windows(2) {
            let segment = self.shortest_path(pair[0], pair[1])?;
            if combined.is_empty() {
                combined.extend(segment);
            } else {
                combined.extend(segment.into_iter().skip(1));
            }
        }
        Some(combined)
    }

    fn add_edge(&mut self, a: PointKey, b: PointKey) {
        if a == b {
            return;
        }
        let distance = distance_m(a.point(), b.point());
        let a_neighbors = self.neighbors.entry(a).or_default();
        a_neighbors
            .entry(b)
            .and_modify(|known| *known = known.min(distance))
            .or_insert(distance);
        let b_neighbors = self.neighbors.entry(b).or_default();
        b_neighbors
            .entry(a)
            .and_modify(|known| *known = known.min(distance))
            .or_insert(distance);
    }

    fn connect_nearby_points(&mut self, distance_limit_m: f64) {
        if self.neighbors.is_empty() {
            return;
        }
        let cell_size_m = distance_limit_m.max(1.0);
        let mut buckets: HashMap<(i64, i64), Vec<PointKey>> = HashMap::new();
        let mut meters = BTreeMap::new();
        for node in self.neighbors.keys().copied() {
            let point = node.point();
            let xy = (
                point.longitude_deg
                    * LONGITUDE_METERS_PER_DEGREE
                    * point.latitude_deg.to_radians().cos(),
                point.latitude_deg * LATITUDE_METERS_PER_DEGREE,
            );
            let cell = (
                (xy.0 / cell_size_m).floor() as i64,
                (xy.1 / cell_size_m).floor() as i64,
            );
            buckets.entry(cell).or_default().push(node);
            meters.insert(node, xy);
        }

        let mut edges = Vec::new();
        for (&(cell_x, cell_y), nodes) in &buckets {
            let mut candidates = Vec::new();
            for delta_x in -1..=1 {
                for delta_y in -1..=1 {
                    if let Some(bucket) = buckets.get(&(cell_x + delta_x, cell_y + delta_y)) {
                        candidates.extend(bucket.iter().copied());
                    }
                }
            }
            for &a in nodes {
                for &b in &candidates {
                    if b <= a {
                        continue;
                    }
                    let a_xy = meters[&a];
                    let b_xy = meters[&b];
                    if (a_xy.0 - b_xy.0).hypot(a_xy.1 - b_xy.1) <= distance_limit_m {
                        edges.push((a, b));
                    }
                }
            }
        }
        for (a, b) in edges {
            self.add_edge(a, b);
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum RoutePlannerError {
    InvalidCoordinate {
        latitude_deg: f64,
        longitude_deg: f64,
    },
    InvalidSpacing {
        spacing_m: f64,
    },
    InvalidConnectionLimit {
        connection_limit_m: f64,
    },
}

impl fmt::Display for RoutePlannerError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidCoordinate {
                latitude_deg,
                longitude_deg,
            } => write!(
                formatter,
                "invalid GPS coordinate ({latitude_deg}, {longitude_deg})"
            ),
            Self::InvalidSpacing { spacing_m } => {
                write!(formatter, "route spacing must be finite and positive, got {spacing_m}")
            }
            Self::InvalidConnectionLimit { connection_limit_m } => write!(
                formatter,
                "connection distance must be finite and non-negative, got {connection_limit_m}"
            ),
        }
    }
}

impl std::error::Error for RoutePlannerError {}

