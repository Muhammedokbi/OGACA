//! Stateful, hardware-independent decision logic for the independent LiDAR stop gate.

#[derive(Debug, Clone, Copy)]
pub struct SafetyGate {
    stopped: bool,
    obstacle_since: Option<f64>,
    clear_since: Option<f64>,
    trigger_confirm_s: f64,
    release_margin_m: f64,
    release_hold_s: f64,
    horizon_m: f64,
}

impl SafetyGate {
    pub fn new(horizon_m: f64, trigger_confirm_s: f64, release_margin_m: f64, release_hold_s: f64) -> Self {
        Self { stopped: false, obstacle_since: None, clear_since: None,
            trigger_confirm_s, release_margin_m, release_hold_s, horizon_m }
    }

    /// `None` distance means no corridor point. A stale cloud always fails safe.
    pub fn update(&mut self, now_s: f64, fresh: bool, forward_distance_m: Option<f64>) -> bool {
        if !fresh {
            self.stopped = true;
            self.obstacle_since = None;
            self.clear_since = None;
            return self.stopped;
        }
        if forward_distance_m.is_some_and(|d| d <= self.horizon_m) {
            self.clear_since = None;
            let since = *self.obstacle_since.get_or_insert(now_s);
            if !self.stopped && now_s - since >= self.trigger_confirm_s {
                self.stopped = true;
            }
        } else {
            self.obstacle_since = None;
            let clear = forward_distance_m.map_or(true, |d| d > self.horizon_m + self.release_margin_m);
            if clear {
                let since = *self.clear_since.get_or_insert(now_s);
                if self.stopped && now_s - since >= self.release_hold_s {
                    self.stopped = false;
                }
            } else {
                self.clear_since = None;
            }
        }
        self.stopped
    }
}

#[repr(C)]
pub struct SafetyGateHandle(SafetyGate);

#[no_mangle]
pub extern "C" fn ogaca_safety_gate_create(
    horizon_m: f64, trigger_confirm_s: f64, release_margin_m: f64, release_hold_s: f64,
) -> *mut SafetyGateHandle {
    Box::into_raw(Box::new(SafetyGateHandle(SafetyGate::new(
        horizon_m, trigger_confirm_s, release_margin_m, release_hold_s,
    ))))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_safety_gate_free(handle: *mut SafetyGateHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_safety_gate_update(
    handle: *mut SafetyGateHandle, now_s: f64, fresh: bool, has_distance: bool,
    distance_m: f64,
) -> bool {
    let Some(handle) = handle.as_mut() else { return true; };
    handle.0.update(now_s, fresh, has_distance.then_some(distance_m))
}
