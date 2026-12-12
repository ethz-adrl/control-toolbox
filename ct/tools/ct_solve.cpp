#include <cctype>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "ct/ct.hpp"

namespace {

// Minimal self-contained JSON parser to keep ct-solve zero-dependency.
struct JsonValue;
using JsonArray = std::vector<JsonValue>;
using JsonObject = std::map<std::string, JsonValue>;

struct JsonValue {
  std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject>
      data;

  bool IsObject() const { return std::holds_alternative<JsonObject>(data); }
  bool IsArray() const { return std::holds_alternative<JsonArray>(data); }
  bool IsNumber() const { return std::holds_alternative<double>(data); }
  bool IsString() const { return std::holds_alternative<std::string>(data); }

  const JsonObject& AsObject() const {
    if (!IsObject()) throw std::invalid_argument("Expected JSON object");
    return std::get<JsonObject>(data);
  }
  const JsonArray& AsArray() const {
    if (!IsArray()) throw std::invalid_argument("Expected JSON array");
    return std::get<JsonArray>(data);
  }
  double AsNumber() const {
    if (!IsNumber()) throw std::invalid_argument("Expected JSON number");
    return std::get<double>(data);
  }
  const std::string& AsString() const {
    if (!IsString()) throw std::invalid_argument("Expected JSON string");
    return std::get<std::string>(data);
  }
};

class JsonParser {
 public:
  explicit JsonParser(const std::string& src) : s_(src) {}

  JsonValue Parse() {
    SkipWs();
    JsonValue v = ParseValue();
    SkipWs();
    if (pos_ != s_.size()) {
      throw std::invalid_argument("Trailing characters in JSON input");
    }
    return v;
  }

 private:
  void SkipWs() {
    while (pos_ < s_.size() &&
           std::isspace(static_cast<unsigned char>(s_[pos_]))) {
      ++pos_;
    }
  }

  char Peek() const {
    if (pos_ >= s_.size())
      throw std::invalid_argument("Unexpected end of JSON");
    return s_[pos_];
  }

  char Get() {
    char c = Peek();
    ++pos_;
    return c;
  }

  JsonValue ParseValue() {
    SkipWs();
    char c = Peek();
    if (c == '{') return ParseObject();
    if (c == '[') return ParseArray();
    if (c == '"') return JsonValue{ParseString()};
    if (c == 't') {
      Expect("true");
      return JsonValue{true};
    }
    if (c == 'f') {
      Expect("false");
      return JsonValue{false};
    }
    if (c == 'n') {
      Expect("null");
      return JsonValue{nullptr};
    }
    return JsonValue{ParseNumber()};
  }

  void Expect(const char* lit) {
    for (const char* p = lit; *p; ++p) {
      if (Get() != *p) {
        throw std::invalid_argument(std::string("Expected ") + lit);
      }
    }
  }

  std::string ParseString() {
    if (Get() != '"') throw std::invalid_argument("Expected quote");
    std::string out;
    while (pos_ < s_.size()) {
      char c = Get();
      if (c == '"') return out;
      if (c == '\\') {
        char esc = Get();
        if (esc == 'n')
          out += '\n';
        else if (esc == 't')
          out += '\t';
        else
          out += esc;
      } else {
        out += c;
      }
    }
    throw std::invalid_argument("Unterminated JSON string");
  }

  double ParseNumber() {
    size_t start = pos_;
    if (s_[pos_] == '-') ++pos_;
    while (pos_ < s_.size() &&
           (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
            s_[pos_] == '.' || s_[pos_] == 'e' || s_[pos_] == 'E' ||
            s_[pos_] == '+' || s_[pos_] == '-')) {
      ++pos_;
    }
    return std::stod(s_.substr(start, pos_ - start));
  }

  JsonValue ParseArray() {
    Get();
    JsonArray arr;
    SkipWs();
    if (Peek() == ']') {
      Get();
      return JsonValue{std::move(arr)};
    }
    while (true) {
      arr.push_back(ParseValue());
      SkipWs();
      char c = Get();
      if (c == ']') break;
      if (c != ',') throw std::invalid_argument("Expected ',' or ']' in array");
    }
    return JsonValue{std::move(arr)};
  }

  JsonValue ParseObject() {
    Get();
    JsonObject obj;
    SkipWs();
    if (Peek() == '}') {
      Get();
      return JsonValue{std::move(obj)};
    }
    while (true) {
      SkipWs();
      std::string key = ParseString();
      SkipWs();
      if (Get() != ':') throw std::invalid_argument("Expected ':' in object");
      obj.emplace(std::move(key), ParseValue());
      SkipWs();
      char c = Get();
      if (c == '}') break;
      if (c != ',')
        throw std::invalid_argument("Expected ',' or '}' in object");
    }
    return JsonValue{std::move(obj)};
  }

  const std::string& s_;
  size_t pos_ = 0;
};

ct::Matrix ToMatrix(const JsonValue& v) {
  const auto& rows = v.AsArray();
  if (rows.empty()) throw std::invalid_argument("Matrix must be non-empty");
  const size_t nrows = rows.size();
  const size_t ncols = rows[0].AsArray().size();
  if (ncols == 0) throw std::invalid_argument("Matrix columns must be > 0");
  ct::Matrix M(static_cast<Eigen::Index>(nrows),
               static_cast<Eigen::Index>(ncols));
  for (size_t i = 0; i < nrows; ++i) {
    const auto& r = rows[i].AsArray();
    if (r.size() != ncols) {
      throw std::invalid_argument("Ragged rows in JSON matrix");
    }
    for (size_t j = 0; j < ncols; ++j) {
      M(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
          r[j].AsNumber();
    }
  }
  return M;
}

ct::Vector ToVector(const JsonValue& v) {
  const auto& arr = v.AsArray();
  ct::Vector vec(static_cast<Eigen::Index>(arr.size()));
  for (size_t i = 0; i < arr.size(); ++i) {
    vec(static_cast<Eigen::Index>(i)) = arr[i].AsNumber();
  }
  return vec;
}

void PrintVector(std::ostream& os, const ct::Vector& v) {
  os << "[";
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    if (i > 0) os << ", ";
    os << v(i);
  }
  os << "]";
}

void PrintMatrix(std::ostream& os, const ct::Matrix& M) {
  os << "[";
  for (Eigen::Index i = 0; i < M.rows(); ++i) {
    if (i > 0) os << ", ";
    os << "[";
    for (Eigen::Index j = 0; j < M.cols(); ++j) {
      if (j > 0) os << ", ";
      os << M(i, j);
    }
    os << "]";
  }
  os << "]";
}

int RunLqrOrDlqr(const JsonObject& obj, bool discrete) {
  ct::Matrix A = ToMatrix(obj.at("A"));
  ct::Matrix B = ToMatrix(obj.at("B"));
  ct::Matrix Q = ToMatrix(obj.at("Q"));
  ct::Matrix R = ToMatrix(obj.at("R"));
  ct::LqrResult res;
  if (obj.count("N")) {
    ct::Matrix N = ToMatrix(obj.at("N"));
    res = discrete ? ct::Dlqr(A, B, Q, R, N) : ct::Lqr(A, B, Q, R, N);
  } else {
    res = discrete ? ct::Dlqr(A, B, Q, R) : ct::Lqr(A, B, Q, R);
  }
  std::cout << std::setprecision(15);
  std::cout << "{\n  \"converged\": " << (res.converged ? "true" : "false")
            << ",\n  \"K\": ";
  PrintMatrix(std::cout, res.K);
  std::cout << ",\n  \"P\": ";
  PrintMatrix(std::cout, res.P);
  std::cout << "\n}\n";
  return res.converged ? 0 : 2;
}

int RunLqoc(const JsonObject& obj) {
  const int horizon = static_cast<int>(obj.at("horizon").AsNumber());
  ct::Matrix A0 = ToMatrix(obj.at("A"));
  ct::Matrix B0 = ToMatrix(obj.at("B"));
  ct::Matrix Q0 = ToMatrix(obj.at("Q"));
  ct::Matrix R0 = ToMatrix(obj.at("R"));
  const int nx = static_cast<int>(A0.rows());
  const int nu = static_cast<int>(B0.cols());

  ct::LQOCProblem prob;
  prob.Resize(nx, nu, horizon);
  ct::Matrix Qf = obj.count("Qf") ? ToMatrix(obj.at("Qf")) : Q0;
  ct::Vector qk = obj.count("q") ? ToVector(obj.at("q")) : ct::Vector::Zero(nx);
  ct::Vector qN = obj.count("qN") ? ToVector(obj.at("qN")) : qk;
  ct::Vector rk = obj.count("r") ? ToVector(obj.at("r")) : ct::Vector::Zero(nu);
  ct::Vector bk = obj.count("b") ? ToVector(obj.at("b")) : ct::Vector::Zero(nx);
  ct::Matrix Pk =
      obj.count("P") ? ToMatrix(obj.at("P")) : ct::Matrix::Zero(nu, nx);

  for (int k = 0; k < horizon; ++k) {
    prob.A[k] = A0;
    prob.B[k] = B0;
    prob.b[k] = bk;
    prob.Q[k] = Q0;
    prob.R[k] = R0;
    prob.P[k] = Pk;
    prob.q[k] = qk;
    prob.r[k] = rk;
  }
  prob.Q[horizon] = Qf;
  prob.q[horizon] = qN;

  if (obj.count("u_lb") || obj.count("u_ub")) {
    prob.has_u_bounds = true;
    ct::Vector ul = obj.count("u_lb") ? ToVector(obj.at("u_lb"))
                                      : ct::Vector::Constant(nu, -1e12);
    ct::Vector uu = obj.count("u_ub") ? ToVector(obj.at("u_ub"))
                                      : ct::Vector::Constant(nu, 1e12);
    for (int k = 0; k < horizon; ++k) {
      prob.du_lb[k] = ul;
      prob.du_ub[k] = uu;
    }
  }
  if (obj.count("x_lb") || obj.count("x_ub")) {
    prob.has_x_bounds = true;
    ct::Vector xl = obj.count("x_lb") ? ToVector(obj.at("x_lb"))
                                      : ct::Vector::Constant(nx, -1e12);
    ct::Vector xu = obj.count("x_ub") ? ToVector(obj.at("x_ub"))
                                      : ct::Vector::Constant(nx, 1e12);
    for (int k = 1; k <= horizon; ++k) {
      prob.dx_lb[k] = xl;
      prob.dx_ub[k] = xu;
    }
  }

  ct::LQOCSolver solver;
  ct::LQOCProblem::Solution sol;
  const bool ok = solver.Solve(prob, sol);
  std::cout << std::setprecision(15);
  std::cout << "{\n  \"converged\": " << (ok ? "true" : "false")
            << ",\n  \"cost\": " << sol.cost << ",\n  \"dx\": [";
  for (int k = 0; k <= horizon; ++k) {
    if (k > 0) std::cout << ", ";
    PrintVector(std::cout, sol.dx[k]);
  }
  std::cout << "],\n  \"du\": [";
  for (int k = 0; k < horizon; ++k) {
    if (k > 0) std::cout << ", ";
    PrintVector(std::cout, sol.du[k]);
  }
  std::cout << "]\n}\n";
  return ok ? 0 : 2;
}

void PrintUsage() {
  std::cerr << "Usage: ct-solve [--mode lqr|dlqr|lqoc] [--input path.json]\n"
            << "Reads JSON from file or stdin and writes JSON to stdout.\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    std::string mode_override;
    std::string input_path;
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "--mode" && i + 1 < argc) {
        mode_override = argv[++i];
      } else if (arg == "--input" && i + 1 < argc) {
        input_path = argv[++i];
      } else if (arg == "-h" || arg == "--help") {
        PrintUsage();
        return 0;
      } else {
        PrintUsage();
        return 1;
      }
    }

    std::ostringstream ss;
    if (!input_path.empty()) {
      std::ifstream ifs(input_path);
      if (!ifs) {
        throw std::runtime_error("Failed to open input file: " + input_path);
      }
      ss << ifs.rdbuf();
    } else {
      ss << std::cin.rdbuf();
    }

    JsonValue root = JsonParser(ss.str()).Parse();
    const auto& obj = root.AsObject();
    std::string mode = mode_override;
    if (mode.empty() && obj.count("mode")) {
      mode = obj.at("mode").AsString();
    }
    if (mode == "lqr") return RunLqrOrDlqr(obj, false);
    if (mode == "dlqr") return RunLqrOrDlqr(obj, true);
    if (mode == "lqoc") return RunLqoc(obj);
    throw std::invalid_argument("Unsupported or missing mode: " + mode);
  } catch (const std::exception& e) {
    std::cerr << "ct-solve error: " << e.what() << "\n";
    return 1;
  }
}
