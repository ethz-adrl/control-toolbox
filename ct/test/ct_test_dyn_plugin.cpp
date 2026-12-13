#include <cmath>

extern "C" {

void ct_ode(double, const double* x, const double* u, double* dx) {
  // Simple damped pendulum: x = [theta, omega], dx = [omega, -g*sin(theta) -
  // b*omega + u]
  dx[0] = x[1];
  dx[1] = -9.81 * std::sin(x[0]) - 0.1 * x[1] + u[0];
}

void ct_ode_lin(double, const double* x, const double*, double* A_col_major,
                double* B_col_major) {
  A_col_major[0] = 0.0;
  A_col_major[1] = -9.81 * std::cos(x[0]);
  A_col_major[2] = 1.0;
  A_col_major[3] = -0.1;
  B_col_major[0] = 0.0;
  B_col_major[1] = 1.0;
}

void ct_step(double, const double* x, const double* u, double* x_next) {
  constexpr double dt = 0.05;
  x_next[0] = x[0] + dt * x[1];
  x_next[1] = x[1] + dt * (-2.0 * x[0] - 0.3 * x[1] + u[0]);
}

void ct_lin(double, const double*, const double*, double* A_col_major,
            double* B_col_major) {
  constexpr double dt = 0.05;
  // Column-major 2x2 A:
  A_col_major[0] = 1.0;
  A_col_major[1] = -2.0 * dt;
  A_col_major[2] = dt;
  A_col_major[3] = 1.0 - 0.3 * dt;
  // Column-major 2x1 B:
  B_col_major[0] = 0.0;
  B_col_major[1] = dt;
}

}  // extern "C"
