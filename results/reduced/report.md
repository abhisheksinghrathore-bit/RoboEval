# RoboEval / reduced

Paired seeds per condition. Times include only passes. Final error covers completed lifts without collisions or early drops. Tracking covers all attempts until termination.

| Controller | Scene | N | Lift % | Pass % | Collision % | Mean final mm | Mean tracking RMSE mm | Pass time s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| direct | nominal | 100 | 100.0 | 100.0 | 0.0 | 1.24 | 38.30 | 4.27 |
| clearance | nominal | 100 | 100.0 | 100.0 | 0.0 | 1.23 | 26.56 | 4.57 |
| reference | nominal | 100 | 100.0 | 100.0 | 0.0 | 0.44 | 17.11 | 4.82 |
| direct | stress | 100 | 38.0 | 16.0 | 59.0 | 7.35 | 35.68 | 4.27 |
| clearance | stress | 100 | 58.0 | 49.0 | 0.0 | 8.09 | 29.28 | 4.57 |
| reference | stress | 100 | 99.0 | 98.0 | 0.0 | 4.34 | 19.24 | 4.82 |

## Failure review

### direct · stress pass rate change -84.0 percentage points

- **no_lift** × 23 (example seed 4, final distance 413.39 mm). Check pose error and available friction at closure.
- **collision** × 59 (example seed 0, final distance 353.854 mm). Increase vertical clearance before crossing the barrier.
- **off_target** × 2 (example seed 9, final distance 13.072 mm). Check pose estimation bias and settling before release.

### clearance · stress pass rate change -51.0 percentage points

- **no_lift** × 42 (example seed 1, final distance 349.135 mm). Check pose error and available friction at closure.
- **off_target** × 9 (example seed 0, final distance 14.705 mm). Check pose estimation bias and settling before release.

### reference · stress pass rate change -2.0 percentage points

- **no_lift** × 1 (example seed 59, final distance 339.56 mm). Check pose error and available friction at closure.
- **off_target** × 1 (example seed 27, final distance 13.954 mm). Check pose estimation bias and settling before release.
