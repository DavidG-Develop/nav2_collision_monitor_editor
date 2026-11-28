#include "nav2_collision_monitor_editor/yaml_handler.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <vector>


namespace nav2_collision_monitor_editor
{
Configuration loadYaml(const std::filesystem::path & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open " + path.string());
  }
  std::ostringstream buffer;
  buffer << file.rdbuf();
  return Configuration::parse(buffer.str());
}
void saveYaml(
  const Configuration & config, const std::filesystem::path & path,
  bool selected_only, bool overwrite)
{
  std::string pattern = path.string() + ".tmp.XXXXXX";
  std::vector<char> temporary(pattern.begin(), pattern.end());
  temporary.push_back('\0');
  int fd = mkstemp(temporary.data());
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "Creating temporary YAML");
  }
  try {
    const auto text = config.serialize(selected_only) + "\n";
    std::size_t written = 0;
    while (written < text.size()) {
      auto count = write(fd, text.data() + written, text.size() - written);
      if (count < 0 && errno == EINTR) {
        continue;
      }
      if (count <= 0) {
        throw std::system_error(errno, std::generic_category(), "Writing YAML");
      }
      written += count;
    }
    if (fsync(fd) != 0) {
      throw std::system_error(errno, std::generic_category(), "Syncing YAML");
    }
    close(fd);
    fd = -1;
    // link is atomic and fails with EEXIST; avoids a check-then-rename overwrite race.
    if (overwrite) {
      if (rename(temporary.data(), path.c_str()) != 0) {
        throw std::system_error(errno, std::generic_category(), "Replacing YAML");
      }
    } else {
      if (link(temporary.data(), path.c_str()) != 0) {
        throw std::system_error(errno, std::generic_category(), "Saving YAML without overwrite");
      }
      unlink(temporary.data());
    }
  } catch (...) {
    if (fd >= 0) {
      close(fd);
    }
    unlink(temporary.data());
    throw;
  }
}
namespace
{
void flatten(
  const YAML::Node & node, const std::string & prefix,
  std::map<std::string, std::string> & values, int depth = 0)
{
  if (depth > 64) {
    throw std::runtime_error("Parameter tree exceeds 64 levels");
  }
  if (!node.IsMap()) {
    values[prefix] = emitYaml(node);
    return;
  }
  for (const auto & entry : node) {
    auto key = entry.first.as<std::string>();
    flatten(entry.second, prefix.empty() ? key : prefix + "." + key, values, depth + 1);
  }
}
}  // namespace
std::vector<std::string> parameterDiff(const YAML::Node & live, const YAML::Node & draft)
{
  std::map<std::string, std::string> left, right;
  flatten(live, "", left);
  flatten(draft, "", right);
  std::set<std::string> keys;
  for (const auto & entry : left) {
    keys.insert(entry.first);
  }
  for (const auto & entry : right) {
    keys.insert(entry.first);
  }
  std::vector<std::string> result;
  for (const auto & key : keys) {
    const auto a = left.find(key), b = right.find(key);
    const auto av = a != left.end() ? a->second : "<absent>";
    const auto bv = b != right.end() ? b->second : "<absent>";
    if (av != bv) {
      result.push_back(key + ": live=" + av + " → draft=" + bv);
    }
  }
  return result;
}
}  // namespace nav2_collision_monitor_editor
