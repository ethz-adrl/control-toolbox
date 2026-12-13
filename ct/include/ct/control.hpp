#pragma once

#include <cstdint>
#include <limits>
#include <vector>

#include "ct/types.hpp"

namespace ct {

/// Scalar PID controller with derivative filtering, anti-windup integral clamp,
/// and output saturation. Zero heap allocation after construction.
class PID {
 public:
  struct Parameters {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double dt = 0.001;
    double u_min = -std::numeric_limits<double>::infinity();
    double u_max = std::numeric_limits<double>::infinity();
    double i_max = std::numeric_limits<double>::infinity();
    bool anti_windup = true;
  };

  struct Setpoint {
    double state = 0.0;
    double derivative = 0.0;
  };

  PID() = default;
  explicit PID(const Parameters& params);

  void SetParameters(const Parameters& params);
  [[nodiscard]] const Parameters& parameters() const { return params_; }

  void SetSetpoint(double state, double derivative = 0.0);
  [[nodiscard]] const Setpoint& setpoint() const { return setpoint_; }

  void Reset(double initial_state = 0.0, double initial_integral = 0.0);

  /// Computes control output using an externally provided state derivative.
  double Compute(double state, double derivative, double dt = -1.0);

  /// Computes control output estimating the derivative via backward difference.
  double ComputeFromState(double state, double dt = -1.0);

  [[nodiscard]] double integral_error() const { return integral_error_; }

 private:
  double ApplyControl(double error, double d_error, double dt);

  Parameters params_{};
  Setpoint setpoint_{};
  double previous_state_ = 0.0;
  double integral_error_ = 0.0;
  bool has_previous_state_ = false;
};

enum class InterpolationType : std::uint8_t {
  kZeroOrderHold,
  kLinear,
};

/// Time-indexed affine feedback policy:
///   u(t, x) = u_ff(t) + K(t) * (x - x_ref(t)).
/// Pre-allocates interpolation scratch memory so Evaluate() never allocates.
class StateFeedbackPolicy {
 public:
  StateFeedbackPolicy() = default;
  StateFeedbackPolicy(
      int nx, int nu, int num_steps,
      InterpolationType interp = InterpolationType::kZeroOrderHold);

  void Resize(int nx, int nu, int num_steps);

  void SetTrajectory(
      std::vector<double> t, std::vector<Vector> x_ref,
      std::vector<Vector> u_ff, std::vector<Matrix> K,
      InterpolationType interp = InterpolationType::kZeroOrderHold);

  void SetTimeStep(int idx, double t, const ConstVectorRef& x_ref,
                   const ConstVectorRef& u_ff, const ConstMatrixRef& K);

  void set_interpolation(InterpolationType interp) { interp_ = interp; }
  [[nodiscard]] InterpolationType interpolation() const { return interp_; }

  [[nodiscard]] int nx() const { return nx_; }
  [[nodiscard]] int nu() const { return nu_; }
  [[nodiscard]] int num_steps() const { return num_steps_; }

  [[nodiscard]] const std::vector<double>& time() const { return t_; }
  [[nodiscard]] const std::vector<Vector>& x_ref() const { return x_ref_; }
  [[nodiscard]] const std::vector<Vector>& u_ff() const { return u_ff_; }
  [[nodiscard]] const std::vector<Matrix>& K() const { return K_; }

  void Evaluate(double t, const ConstVectorRef& x, VectorRef u) const;

 private:
  int nx_ = 0;
  int nu_ = 0;
  int num_steps_ = 0;
  InterpolationType interp_ = InterpolationType::kZeroOrderHold;

  std::vector<double> t_;
  std::vector<Vector> x_ref_;
  std::vector<Vector> u_ff_;
  std::vector<Matrix> K_;

  mutable Vector dx_scratch_;
  mutable Vector x_ref_scratch_;
  mutable Vector u_ff_scratch_;
  mutable Matrix K_scratch_;
};

}  // namespace ct
