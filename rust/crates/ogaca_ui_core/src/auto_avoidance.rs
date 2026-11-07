//! Timer and transition decisions for the Nav2 avoidance supervisor.
//! ROS messages and Nav2 actions remain in the C++/temporary ROS adapter.

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum AvoidanceState { Normal=0, Stopping=1, Planning=2, Navigating=3, Blocked=4, Cooldown=5 }

/// Decisions returned to the ROS adapter for its side effects.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum AvoidanceAction {
    None=0, CooldownElapsed=1, HoldBlocked=2, RetryBlocked=3, Trigger=4,
    HoldStopping=5, StartPlanning=6, PlanCandidate=7, NavigationTimeout=8,
    NavigateTick=9,
}

pub struct AvoidanceController {
    state: AvoidanceState,
    entered_at: f64,
    cooldown_until: f64,
    trigger_candidate_since: Option<f64>,
    trigger_confirm_s: f64,
    stop_before_nav_s: f64,
    blocked_retry_s: f64,
    navigate_timeout_s: f64,
}

impl AvoidanceController {
    pub fn new(now: f64, trigger_confirm_s: f64, stop_before_nav_s: f64,
        blocked_retry_s: f64, navigate_timeout_s: f64) -> Self {
        Self { state: AvoidanceState::Normal, entered_at: now, cooldown_until: 0.0,
            trigger_candidate_since: None, trigger_confirm_s, stop_before_nav_s,
            blocked_retry_s, navigate_timeout_s }
    }

    pub fn set_state(&mut self, state: AvoidanceState, now: f64, cooldown_until: f64) {
        self.state = state;
        self.entered_at = now;
        self.cooldown_until = cooldown_until;
        if state != AvoidanceState::Normal { self.trigger_candidate_since = None; }
    }

    pub fn tick(&mut self, now: f64, sensors_fresh: bool, nav2_ready: bool,
        collision: bool, compute_in_flight: bool, navigate_started_at: Option<f64>) -> AvoidanceAction {
        match self.state {
            AvoidanceState::Cooldown => {
                if now >= self.cooldown_until { AvoidanceAction::CooldownElapsed }
                else { AvoidanceAction::None }
            }
            AvoidanceState::Blocked => {
                if now - self.entered_at >= self.blocked_retry_s { AvoidanceAction::RetryBlocked }
                else { AvoidanceAction::HoldBlocked }
            }
            _ if !sensors_fresh => AvoidanceAction::None,
            AvoidanceState::Normal => {
                if !nav2_ready || !collision {
                    self.trigger_candidate_since = None;
                    return AvoidanceAction::None;
                }
                let since = *self.trigger_candidate_since.get_or_insert(now);
                if now - since >= self.trigger_confirm_s { AvoidanceAction::Trigger }
                else { AvoidanceAction::None }
            }
            AvoidanceState::Stopping => {
                if now - self.entered_at >= self.stop_before_nav_s { AvoidanceAction::StartPlanning }
                else { AvoidanceAction::HoldStopping }
            }
            AvoidanceState::Planning => {
                if compute_in_flight { AvoidanceAction::None }
                else { AvoidanceAction::PlanCandidate }
            }
            AvoidanceState::Navigating => {
                if navigate_started_at.map_or(false, |started| now - started > self.navigate_timeout_s) {
                    AvoidanceAction::NavigationTimeout
                } else { AvoidanceAction::NavigateTick }
            }
        }
    }
}

pub fn passed_obstacle(trigger: (f64, f64, f64), current: (f64, f64, f64),
    obstacle_forward_m: f64, minimum_progress_m: f64, pass_margin_m: f64,
    heading_tolerance_rad: f64, corridor_clear: bool) -> (bool, f64) {
    let progress = (current.0-trigger.0)*trigger.2.cos() + (current.1-trigger.1)*trigger.2.sin();
    let required = minimum_progress_m.max(obstacle_forward_m + pass_margin_m);
    let heading_error = crate::navigation_geometry::normalize_angle(current.2-trigger.2).abs();
    (progress >= required && heading_error <= heading_tolerance_rad && corridor_clear, progress)
}

#[repr(C)]
pub struct AvoidanceControllerHandle(pub(crate) AvoidanceController);
