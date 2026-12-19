#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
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

constexpr int kMaxJsonDepth = 64;
constexpr int kMaxHorizon = 10000;

struct JsonValue;
using JsonArray = std::vector<JsonValue>;
using JsonObject = std::map<std::string, JsonValue>;

struct JsonValue {
  std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject>
      data;

  [[nodiscard]] bool IsObject() const {
    return std::holds_alternative<JsonObject>(data);
  }
  [[nodiscard]] bool IsArray() const {
    return std::holds_alternative<JsonArray>(data);
  }
  [[nodiscard]] bool IsNumber() const {
    return std::holds_alternative<double>(data);
  }
  [[nodiscard]] bool IsString() const {
    return std::holds_alternative<std::string>(data);
  }

  [[nodiscard]] const JsonObject& AsObject() const {
    if (!IsObject()) throw std::invalid_argument("Expected JSON object");
    return std::get<JsonObject>(data);
  }
  [[nodiscard]] const JsonArray& AsArray() const {
    if (!IsArray()) throw std::invalid_argument("Expected JSON array");
    return std::get<JsonArray>(data);
  }
  [[nodiscard]] double AsNumber() const {
    if (!IsNumber()) throw std::invalid_argument("Expected JSON number");
    return std::get<double>(data);
  }
  [[nodiscard]] const std::string& AsString() const {
    if (!IsString()) throw std::invalid_argument("Expected JSON string");
    return std::get<std::string>(data);
  }
};

class JsonParser {
 public:
  explicit JsonParser(std::string src) : s_(std::move(src)) {}

  JsonValue Parse() {
    SkipWs();
    JsonValue v = ParseValue(0);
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

  [[nodiscard]] char Peek() const {
    if (pos_ >= s_.size()) {
      throw std::invalid_argument("Unexpected end of JSON");
    }
    return s_[pos_];
  }

  char Get() {
    char c = Peek();
    ++pos_;
    return c;
  }

  JsonValue ParseValue(int depth) {
    if (depth > kMaxJsonDepth) {
      throw std::invalid_argument("JSON nesting exceeds maximum depth");
    }
    SkipWs();
    char c = Peek();
    if (c == '{') return ParseObject(depth + 1);
    if (c == '[') return ParseArray(depth + 1);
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
    for (const char* p = lit; *p != '\0'; ++p) {
      if (Get() != *p) {
        throw std::invalid_argument(std::string("Expected ") + lit);
      }
    }
  }

  static void AppendUtf8(std::string& out, unsigned cp) {
    if (cp <= 0x7Fu) {
      out += static_cast<char>(cp);
    } else if (cp <= 0x7FFu) {
      out += static_cast<char>(0xC0u | ((cp >> 6) & 0x1Fu));
      out += static_cast<char>(0x80u | (cp & 0x3Fu));
    } else if (cp <= 0xFFFFu) {
      out += static_cast<char>(0xE0u | ((cp >> 12) & 0x0Fu));
      out += static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu));
      out += static_cast<char>(0x80u | (cp & 0x3Fu));
    } else {
      out += static_cast<char>(0xF0u | ((cp >> 18) & 0x07u));
      out += static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu));
      out += static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu));
      out += static_cast<char>(0x80u | (cp & 0x3Fu));
    }
  }

  unsigned ParseHex4() {
    unsigned code = 0;
    for (int i = 0; i < 4; ++i) {
      const char h = Get();
      code <<= 4;
      if (h >= '0' && h <= '9') {
        code |= static_cast<unsigned>(h - '0');
      } else if (h >= 'a' && h <= 'f') {
        code |= static_cast<unsigned>(10 + (h - 'a'));
      } else if (h >= 'A' && h <= 'F') {
        code |= static_cast<unsigned>(10 + (h - 'A'));
      } else {
        throw std::invalid_argument("Invalid \\uXXXX hex escape in JSON");
      }
    }
    return code;
  }

  std::string ParseString() {
    if (Get() != '"') throw std::invalid_argument("Expected quote");
    std::string out;
    while (pos_ < s_.size()) {
      const auto uc = static_cast<unsigned char>(Get());
      const char c = static_cast<char>(uc);
      if (c == '"') return out;
      if (uc < 0x20u) {
        throw std::invalid_argument(
            "Unescaped control character in JSON string");
      }
      if (c == '\\') {
        char esc = Get();
        if (esc == '"') {
          out += '"';
        } else if (esc == '\\') {
          out += '\\';
        } else if (esc == '/') {
          out += '/';
        } else if (esc == 'b') {
          out += '\b';
        } else if (esc == 'f') {
          out += '\f';
        } else if (esc == 'n') {
          out += '\n';
        } else if (esc == 't') {
          out += '\t';
        } else if (esc == 'r') {
          out += '\r';
        } else if (esc == 'u') {
          unsigned cp = ParseHex4();
          if (cp >= 0xD800u && cp <= 0xDBFFu) {
            if (Get() != '\\' || Get() != 'u') {
              throw std::invalid_argument(
                  "Expected low surrogate after high surrogate in JSON");
            }
            const unsigned lo = ParseHex4();
            if (lo < 0xDC00u || lo > 0xDFFFu) {
              throw std::invalid_argument(
                  "Invalid low surrogate in JSON string");
            }
            cp = 0x10000u + (((cp - 0xD800u) << 10) | (lo - 0xDC00u));
          } else if (cp >= 0xDC00u && cp <= 0xDFFFu) {
            throw std::invalid_argument(
                "Unpaired low surrogate in JSON string");
          }
          AppendUtf8(out, cp);
        } else {
          throw std::invalid_argument(
              std::string("Invalid JSON escape sequence: \\") + esc);
        }
      } else {
        out += c;
      }
    }
    throw std::invalid_argument("Unterminated JSON string");
  }

  double ParseNumber() {
    const size_t start = pos_;
    if (pos_ < s_.size() && s_[pos_] == '-') ++pos_;
    if (pos_ >= s_.size() ||
        !std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
      throw std::invalid_argument("Invalid JSON number");
    }
    if (s_[pos_] == '0') {
      ++pos_;
      if (pos_ < s_.size() &&
          std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        throw std::invalid_argument("Leading zero in JSON number");
      }
    } else {
      while (pos_ < s_.size() &&
             std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        ++pos_;
      }
    }
    if (pos_ < s_.size() && s_[pos_] == '.') {
      ++pos_;
      if (pos_ >= s_.size() ||
          !std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        throw std::invalid_argument("Expected digit after decimal point");
      }
      while (pos_ < s_.size() &&
             std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        ++pos_;
      }
    }
    if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < s_.size() && (s_[pos_] == '+' || s_[pos_] == '-')) {
        ++pos_;
      }
      if (pos_ >= s_.size() ||
          !std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        throw std::invalid_argument("Expected digit in JSON exponent");
      }
      while (pos_ < s_.size() &&
             std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        ++pos_;
      }
    }
    const std::string token = s_.substr(start, pos_ - start);
    errno = 0;
    char* end = nullptr;
    const double val = std::strtod(token.c_str(), &end);
    // Allow IEEE subnormal underflow to 0.0 (errno == ERANGE with small val),
    // while rejecting overflow to +-inf.
    if (end != token.c_str() + token.size() || !std::isfinite(val)) {
      throw std::invalid_argument("Invalid or overflowing JSON number: " +
                                  token);
    }
    return val;
  }

  JsonValue ParseArray(int depth) {
    Get();
    JsonArray arr;
    SkipWs();
    if (Peek() == ']') {
      Get();
      return JsonValue{std::move(arr)};
    }
    while (true) {
      arr.push_back(ParseValue(depth));
      SkipWs();
      char c = Get();
      if (c == ']') break;
      if (c != ',') throw std::invalid_argument("Expected ',' or ']' in array");
    }
    return JsonValue{std::move(arr)};
  }

  JsonValue ParseObject(int depth) {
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
      obj.emplace(std::move(key), ParseValue(depth));
      SkipWs();
      char c = Get();
      if (c == '}') break;
      if (c != ',') {
        throw std::invalid_argument("Expected ',' or '}' in object");
      }
    }
    return JsonValue{std::move(obj)};
  }

  std::string s_;
  size_t pos_ = 0;
};

const JsonValue& RequireField(const JsonObject& obj, const char* key) {
  auto it = obj.find(key);
  if (it == obj.end()) {
    throw std::invalid_argument(std::string("Missing required JSON key: ") +
                                key);
  }
  return it->second;
}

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
  if (arr.empty()) throw std::invalid_argument("Vector must be non-empty");
  ct::Vector vec(static_cast<Eigen::Index>(arr.size()));
  for (size_t i = 0; i < arr.size(); ++i) {
    vec(static_cast<Eigen::Index>(i)) = arr[i].AsNumber();
  }
  return vec;
}

void PrintJsonNumber(std::ostream& os, double v) {
  if (std::isfinite(v)) {
    os << v;
  } else {
    os << "null";
  }
}

void PrintVector(std::ostream& os, const ct::Vector& v) {
  os << "[";
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    if (i > 0) os << ", ";
    PrintJsonNumber(os, v(i));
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
      PrintJsonNumber(os, M(i, j));
    }
    os << "]";
  }
  os << "]";
}

int RunLqrOrDlqr(const JsonObject& obj, bool discrete) {
  const ct::Matrix A = ToMatrix(RequireField(obj, "A"));
  const ct::Matrix B = ToMatrix(RequireField(obj, "B"));
  const ct::Matrix Q = ToMatrix(RequireField(obj, "Q"));
  const ct::Matrix R = ToMatrix(RequireField(obj, "R"));
  ct::LqrResult res;
  if (obj.contains("N")) {
    const ct::Matrix N = ToMatrix(obj.at("N"));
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
  const double horizon_num = RequireField(obj, "horizon").AsNumber();
  if (horizon_num < 1.0 || horizon_num > kMaxHorizon ||
      std::floor(horizon_num) != horizon_num) {
    throw std::invalid_argument("horizon must be an integer in [1, 10000]");
  }
  const int horizon = static_cast<int>(horizon_num);

  const ct::Matrix A0 = ToMatrix(RequireField(obj, "A"));
  const ct::Matrix B0 = ToMatrix(RequireField(obj, "B"));
  const ct::Matrix Q0 = ToMatrix(RequireField(obj, "Q"));
  const ct::Matrix R0 = ToMatrix(RequireField(obj, "R"));
  ct::detail::CheckSquare(A0, "A");
  const int nx = static_cast<int>(A0.rows());
  const int nu = static_cast<int>(B0.cols());
  ct::detail::CheckPositive(nu, "nu");
  ct::detail::CheckShape(B0, nx, nu, "B");
  ct::detail::CheckShape(Q0, nx, nx, "Q");
  ct::detail::CheckShape(R0, nu, nu, "R");

  const ct::Matrix Qf = obj.contains("Qf") ? ToMatrix(obj.at("Qf")) : Q0;
  ct::detail::CheckShape(Qf, nx, nx, "Qf");
  const ct::Vector qk =
      obj.contains("q") ? ToVector(obj.at("q")) : ct::Vector::Zero(nx);
  ct::detail::CheckSize(qk, nx, "q");
  const ct::Vector qN = obj.contains("qN") ? ToVector(obj.at("qN")) : qk;
  ct::detail::CheckSize(qN, nx, "qN");
  const ct::Vector rk =
      obj.contains("r") ? ToVector(obj.at("r")) : ct::Vector::Zero(nu);
  ct::detail::CheckSize(rk, nu, "r");
  const ct::Vector bk =
      obj.contains("b") ? ToVector(obj.at("b")) : ct::Vector::Zero(nx);
  ct::detail::CheckSize(bk, nx, "b");
  const ct::Matrix Pk =
      obj.contains("P") ? ToMatrix(obj.at("P")) : ct::Matrix::Zero(nu, nx);
  ct::detail::CheckShape(Pk, nu, nx, "P");

  ct::LQOCProblem prob;
  prob.Resize(nx, nu, horizon);
  const auto horizon_sz = static_cast<std::size_t>(horizon);
  for (std::size_t k = 0; k < horizon_sz; ++k) {
    prob.A[k] = A0;
    prob.B[k] = B0;
    prob.b[k] = bk;
    prob.Q[k] = Q0;
    prob.R[k] = R0;
    prob.P[k] = Pk;
    prob.q[k] = qk;
    prob.r[k] = rk;
  }
  prob.Q[horizon_sz] = Qf;
  prob.q[horizon_sz] = qN;

  if (obj.contains("u_lb") || obj.contains("u_ub")) {
    prob.has_u_bounds = true;
    const ct::Vector ul = obj.contains("u_lb")
                              ? ToVector(obj.at("u_lb"))
                              : ct::Vector::Constant(nu, -1e12);
    const ct::Vector uu = obj.contains("u_ub") ? ToVector(obj.at("u_ub"))
                                               : ct::Vector::Constant(nu, 1e12);
    ct::detail::CheckBounds(ul, uu, nu, "u_bounds");
    for (std::size_t k = 0; k < horizon_sz; ++k) {
      prob.du_lb[k] = ul;
      prob.du_ub[k] = uu;
    }
  }
  if (obj.contains("x_lb") || obj.contains("x_ub")) {
    prob.has_x_bounds = true;
    const ct::Vector xl = obj.contains("x_lb")
                              ? ToVector(obj.at("x_lb"))
                              : ct::Vector::Constant(nx, -1e12);
    const ct::Vector xu = obj.contains("x_ub") ? ToVector(obj.at("x_ub"))
                                               : ct::Vector::Constant(nx, 1e12);
    ct::detail::CheckBounds(xl, xu, nx, "x_bounds");
    for (std::size_t k = 1; k <= horizon_sz; ++k) {
      prob.dx_lb[k] = xl;
      prob.dx_ub[k] = xu;
    }
  }

  ct::LQOCSolver solver;
  ct::LQOCProblem::Solution sol;
  const bool ok = solver.Solve(prob, sol);
  std::cout << std::setprecision(15);
  std::cout << "{\n  \"converged\": " << (ok ? "true" : "false")
            << ",\n  \"cost\": ";
  PrintJsonNumber(std::cout, sol.cost);
  std::cout << ",\n  \"dx\": [";
  for (std::size_t k = 0; k <= horizon_sz; ++k) {
    if (k > 0) std::cout << ", ";
    PrintVector(std::cout, sol.dx[k]);
  }
  std::cout << "],\n  \"du\": [";
  for (std::size_t k = 0; k < horizon_sz; ++k) {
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
    std::string mode;
    std::string input_path;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--mode" && i + 1 < argc) {
        mode = argv[++i];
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

    std::string raw;
    if (!input_path.empty()) {
      std::ifstream ifs(input_path);
      if (!ifs) {
        throw std::runtime_error("Failed to open input file: " + input_path);
      }
      std::ostringstream ss;
      ss << ifs.rdbuf();
      raw = ss.str();
    } else {
      std::ostringstream ss;
      ss << std::cin.rdbuf();
      raw = ss.str();
    }

    const JsonValue root = JsonParser(raw).Parse();
    const JsonObject& obj = root.AsObject();
    if (mode.empty() && obj.contains("mode")) {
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
