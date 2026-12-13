#pragma once

#include <string>
#include <vector>

#include "ct/types.hpp"

namespace ct::io {

struct TrajectoryRecord {
  std::vector<double> time;
  std::vector<Vector> x;
  std::vector<Vector> u;
};

struct DiagnosticsRecord {
  std::string solver;
  bool converged = false;
  int iterations = 0;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  double solve_ms = 0.0;
  double max_defect_norm = 0.0;
  double max_constraint_violation = 0.0;
};

[[nodiscard]] std::string TrajectoryToCsv(const TrajectoryRecord& traj);
void WriteTrajectoryCsv(const std::string& path, const TrajectoryRecord& traj);

[[nodiscard]] std::string TrajectoryToJson(
    const TrajectoryRecord& traj,
    const DiagnosticsRecord* diagnostics = nullptr);
void WriteTrajectoryJson(const std::string& path, const TrajectoryRecord& traj,
                         const DiagnosticsRecord* diagnostics = nullptr);

}  // namespace ct::io
