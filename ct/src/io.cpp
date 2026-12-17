#include "ct/io.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace ct::io {

namespace {

std::string EscapeJson(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (const char ch : s) {
    switch (ch) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default: {
        const auto uch = static_cast<unsigned char>(ch);
        if (uch < 0x20) {
          char buf[7];
          std::snprintf(buf, sizeof(buf), "\\u%04x", uch);
          out += buf;
        } else {
          out += ch;
        }
        break;
      }
    }
  }
  return out;
}

void AppendJsonNumber(std::ostringstream& os, double v) {
  if (std::isfinite(v)) {
    os << v;
  } else {
    os << "null";
  }
}

void ValidateRecord(const TrajectoryRecord& traj) {
  if (traj.x.empty()) {
    throw std::invalid_argument("TrajectoryRecord x must not be empty");
  }
  if (!traj.time.empty() && traj.time.size() != traj.x.size()) {
    throw std::invalid_argument("TrajectoryRecord time size must equal x size");
  }
  if (!traj.u.empty() && traj.u.size() != traj.x.size() &&
      traj.u.size() + 1 != traj.x.size()) {
    throw std::invalid_argument(
        "TrajectoryRecord u size must equal x size or x.size() - 1");
  }
  const Eigen::Index nx = traj.x[0].size();
  for (std::size_t k = 0; k < traj.x.size(); ++k) {
    if (traj.x[k].size() != nx) {
      throw std::invalid_argument(
          "TrajectoryRecord x[k] dimensions must be uniform");
    }
  }
  if (!traj.u.empty()) {
    const Eigen::Index nu = traj.u[0].size();
    for (std::size_t k = 0; k < traj.u.size(); ++k) {
      if (traj.u[k].size() != nu) {
        throw std::invalid_argument(
            "TrajectoryRecord u[k] dimensions must be uniform");
      }
    }
  }
}

}  // namespace

std::string TrajectoryToCsv(const TrajectoryRecord& traj) {
  ValidateRecord(traj);
  const int nx = static_cast<int>(traj.x[0].size());
  const int nu = traj.u.empty() ? 0 : static_cast<int>(traj.u[0].size());

  std::ostringstream os;
  os.imbue(std::locale::classic());
  os << std::setprecision(10);
  os << "t";
  for (int i = 0; i < nx; ++i) {
    os << ",x" << i;
  }
  for (int i = 0; i < nu; ++i) {
    os << ",u" << i;
  }
  os << '\n';

  for (std::size_t k = 0; k < traj.x.size(); ++k) {
    const double t = traj.time.empty() ? static_cast<double>(k) : traj.time[k];
    os << t;
    for (int i = 0; i < nx; ++i) {
      os << ',' << traj.x[k](i);
    }
    for (int i = 0; i < nu; ++i) {
      os << ',';
      if (k < traj.u.size()) {
        os << traj.u[k](i);
      }
    }
    os << '\n';
  }
  return os.str();
}

void WriteTrajectoryCsv(const std::string& path, const TrajectoryRecord& traj) {
  const std::string csv = TrajectoryToCsv(traj);
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("Failed to open CSV output file: " + path);
  }
  out << csv;
  out.flush();
  if (!out) {
    throw std::runtime_error("Failed to write CSV output file: " + path);
  }
  out.close();
  if (!out) {
    throw std::runtime_error("Failed to close CSV output file: " + path);
  }
}

std::string TrajectoryToJson(const TrajectoryRecord& traj,
                             const DiagnosticsRecord* diagnostics) {
  ValidateRecord(traj);
  std::ostringstream os;
  os.imbue(std::locale::classic());
  os << std::setprecision(10);
  os << "{\n";

  os << "  \"time\": [";
  for (std::size_t k = 0; k < traj.x.size(); ++k) {
    if (k > 0) os << ", ";
    const double t = traj.time.empty() ? static_cast<double>(k) : traj.time[k];
    AppendJsonNumber(os, t);
  }
  os << "],\n";

  os << "  \"x\": [\n";
  for (std::size_t k = 0; k < traj.x.size(); ++k) {
    os << "    [";
    for (int i = 0; i < traj.x[k].size(); ++i) {
      if (i > 0) os << ", ";
      AppendJsonNumber(os, traj.x[k](i));
    }
    os << "]" << (k + 1 < traj.x.size() ? "," : "") << "\n";
  }
  os << "  ],\n";

  os << "  \"u\": [\n";
  for (std::size_t k = 0; k < traj.u.size(); ++k) {
    os << "    [";
    for (int i = 0; i < traj.u[k].size(); ++i) {
      if (i > 0) os << ", ";
      AppendJsonNumber(os, traj.u[k](i));
    }
    os << "]" << (k + 1 < traj.u.size() ? "," : "") << "\n";
  }
  os << "  ]";

  if (diagnostics != nullptr) {
    os << ",\n  \"diagnostics\": {\n";
    os << R"(    "solver": ")" << EscapeJson(diagnostics->solver) << R"(",
)";
    os << "    \"converged\": " << (diagnostics->converged ? "true" : "false")
       << ",\n";
    os << "    \"iterations\": " << diagnostics->iterations << ",\n";
    os << "    \"initial_cost\": ";
    AppendJsonNumber(os, diagnostics->initial_cost);
    os << ",\n";
    os << "    \"final_cost\": ";
    AppendJsonNumber(os, diagnostics->final_cost);
    os << ",\n";
    os << "    \"solve_ms\": ";
    AppendJsonNumber(os, diagnostics->solve_ms);
    os << ",\n";
    os << "    \"max_defect_norm\": ";
    AppendJsonNumber(os, diagnostics->max_defect_norm);
    os << ",\n";
    os << "    \"max_constraint_violation\": ";
    AppendJsonNumber(os, diagnostics->max_constraint_violation);
    os << "\n  }\n";
  } else {
    os << "\n";
  }
  os << "}\n";
  return os.str();
}

void WriteTrajectoryJson(const std::string& path, const TrajectoryRecord& traj,
                         const DiagnosticsRecord* diagnostics) {
  const std::string json = TrajectoryToJson(traj, diagnostics);
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("Failed to open JSON output file: " + path);
  }
  out << json;
  out.flush();
  if (!out) {
    throw std::runtime_error("Failed to write JSON output file: " + path);
  }
  out.close();
  if (!out) {
    throw std::runtime_error("Failed to close JSON output file: " + path);
  }
}

}  // namespace ct::io
