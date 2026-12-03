#pragma once

namespace training {
struct BallisticSolution {
  double theta = 0;  // rad，抬头为正
  double flight_time = 0;  // s
  bool solvable = false;
};

BallisticSolution solve_ballistic(double speed_mps, double horizontal_m, double height_m);

// Optional quadratic-drag low-trajectory solver. drag_coefficient is Cd, mass is kg,
// diameter is m; air density is 1.225 kg/m^3. Returns the lower-angle solution.
// Cd<=0 falls back to the analytic no-drag solver.
BallisticSolution solve_ballistic_drag(double speed_mps, double horizontal_m, double height_m,
                                       double drag_coefficient, double mass_kg,
                                       double diameter_m);
}  // namespace training
