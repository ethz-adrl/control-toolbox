#pragma once

#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace ct::models {

/// Returns the list of curated model names shipped in ct_models.
inline std::vector<std::string> ListModels() {
  return {
      "pendulum", "double_pendulum", "quadrotor",         "quadrotor_with_load",
      "panda",    "anymal_c",        "humanoid_dual_arm",
  };
}

/// Resolves the ct_models assets root directory across environment override,
/// build-tree source path, or installed prefix path.
inline std::string AssetDir() {
  namespace fs = std::filesystem;
  if (const char* env_dir = std::getenv("CT_MODELS_ASSET_DIR")) {
    if (fs::exists(env_dir)) {
      return fs::canonical(env_dir).string();
    }
  }
#ifdef CT_MODELS_SOURCE_ASSET_DIR
  if (fs::exists(CT_MODELS_SOURCE_ASSET_DIR)) {
    return fs::canonical(CT_MODELS_SOURCE_ASSET_DIR).string();
  }
#endif
#ifdef CT_MODELS_INSTALL_ASSET_DIR
  if (fs::exists(CT_MODELS_INSTALL_ASSET_DIR)) {
    return fs::canonical(CT_MODELS_INSTALL_ASSET_DIR).string();
  }
#endif
  throw std::runtime_error(
      "Could not locate ct_models/assets directory (set CT_MODELS_ASSET_DIR)");
}

inline std::string AssetPath(const std::string& model_name,
                             const std::string& ext) {
  namespace fs = std::filesystem;
  const fs::path p =
      fs::path(AssetDir()) / model_name / (model_name + "." + ext);
  if (!fs::exists(p)) {
    throw std::invalid_argument("Missing ct_models asset: " + p.string());
  }
  return p.string();
}

inline std::string UrdfPath(const std::string& model_name) {
  return AssetPath(model_name, "urdf");
}

inline std::string MjcfPath(const std::string& model_name) {
  return AssetPath(model_name, "xml");
}

}  // namespace ct::models
