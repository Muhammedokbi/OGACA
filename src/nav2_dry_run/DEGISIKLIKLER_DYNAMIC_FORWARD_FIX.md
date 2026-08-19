# Dynamic obstacle / forward-only / GPS route fix

- GPS route conversion is direct ENU again: map +X=East, +Y=North.
  All guessed 180-degree and mirror transforms are disabled.
- Reverse is blocked at planner, candidate validation, command filter,
  velocity smoother, and auto-avoidance output.
- A route is rejected if it contains more than 2 cm reverse travel or goes
  more than 5 cm behind its start heading.
- BackUp behavior plugin is removed.
- Empty LaserScan rays (+inf) are now valid clearing rays in both costmaps.
  This is the key fix for people leaving black trails.
- observation_persistence=0.0 and expected_update_rate=0.0 are explicit.
- Global costmap updates at 5 Hz, local at 10 Hz.
- Inflation radius is 1.60 m to satisfy Smac's footprint optimization check,
  with cost_scaling_factor=30 so the extra potential decays very rapidly.
- /merve remains disabled.
- The old changing 'komut zaman aşımına uğradı' message is replaced by one
  static stop message.
