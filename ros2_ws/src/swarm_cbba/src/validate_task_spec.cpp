// /validate 的指令版（PLN-2，2026-12-01）：不用起 ROS，給積木編輯器（羅凡）、範本作者、測試腳本直接檢查一份 TaskSpec
//
//   ros2 run swarm_cbba validate_task_spec --registry <repo>/registry --site <repo>/site-config/yard spec.json
//   cat request.json | ros2 run swarm_cbba validate_task_spec --registry … --site …        （沒給檔案讀 stdin）
//
// 輸入是 /validate 的請求（{"task_spec", "fleet_state", "options"}）或直接一份 TaskSpec；輸出 api.md 第 2 節的回應 JSON。
// --registry、--site 沒給時用環境變數 CBBA_REGISTRY_DIR、CBBA_SITE_DIR。結束碼：0 通過、1 有錯誤、2 用法或註冊表錯誤
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>

#include "swarm_cbba/registry.hpp"
#include "swarm_cbba/task_spec_validator.hpp"

namespace
{
std::string env(const char * name)
{
  const char * v = std::getenv(name);
  return v == nullptr ? std::string() : std::string(v);
}

int usage()
{
  std::cerr << "用法：validate_task_spec [--registry DIR] [--site DIR] [--uav-must-land] [檔案]\n"
            << "  沒給檔案讀 stdin；DIR 預設 CBBA_REGISTRY_DIR、CBBA_SITE_DIR\n";
  return 2;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string registry_dir = env("CBBA_REGISTRY_DIR");
  std::string site_dir = env("CBBA_SITE_DIR");
  std::string file;
  swarm_cbba::GroupValidateOptions options;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if ((a == "--registry" || a == "--site") && i + 1 < argc) {
      (a == "--registry" ? registry_dir : site_dir) = argv[++i];
    } else if (a == "--uav-must-land") {
      options.uav_must_land_at_end = true;
    } else if (a == "-h" || a == "--help") {
      return usage();
    } else if (!a.empty() && a[0] != '-' && file.empty()) {
      file = a;
    } else {
      return usage();
    }
  }
  if (registry_dir.empty()) {
    std::cerr << "要給 --registry（或設 CBBA_REGISTRY_DIR）\n";
    return usage();
  }

  std::string request;
  if (file.empty()) {
    request.assign(std::istreambuf_iterator<char>(std::cin), std::istreambuf_iterator<char>());
  } else {
    std::ifstream in(file);
    if (!in) {
      std::cerr << "讀不到 " << file << "\n";
      return 2;
    }
    std::ostringstream os;
    os << in.rdbuf();
    request = os.str();
  }

  try {
    const swarm_cbba::Registry registry = swarm_cbba::loadRegistry(registry_dir);
    std::optional<swarm_cbba::Site> site;
    if (!site_dir.empty()) {
      site = swarm_cbba::loadSite(site_dir);
    }
    const std::string response =
      swarm_cbba::handleValidateRequest(request, registry, site ? &*site : nullptr, options);
    std::cout << response << std::endl;
    // 回應開頭固定是 {"schema_version":"1.0","ok":…（各層也有 "ok"，不能只找字串）
    return response.rfind("{\"schema_version\":\"1.0\",\"ok\":true", 0) == 0 ? 0 : 1;
  } catch (const std::exception & e) {
    std::cerr << "註冊表或場域設定讀取失敗：" << e.what() << "\n";
    return 2;
  }
}
