#include "file_system.hpp"

#include <cerrno>
#include <limits>
#include <memory>
#include <set>

using namespace espp;

namespace {
#if defined(ESP_PLATFORM)
// Closes the directory in any case
struct DirectoryCloser {
  void operator()(DIR *directory) const { closedir(directory); }
};
using Directory = std::unique_ptr<DIR, DirectoryCloser>;
#endif

// Text of a path, as the system has it. Much smaller than a std::filesystem::path, which
// also stores each of its components
using NativePath = std::filesystem::path::string_type;
constexpr auto SEPARATOR = std::filesystem::path::preferred_separator;

/// Call a function with the name of each entry of a directory, until it returns false.
template <typename Function>
void for_each_name(const NativePath &path, const Function &function, std::error_code &ec) {
#if defined(ESP_PLATFORM)
  const Directory directory(opendir(path.c_str()));
  if (!directory) {
    ec = std::error_code(errno, std::generic_category());
    return;
  }
  ec.clear();
  while (true) {
    errno = 0;
    const struct dirent *entry = readdir(directory.get());
    if (!entry) {
      if (errno != 0) {
        // not the end, so there may be more
        ec = std::error_code(errno, std::generic_category());
      }
      return;
    }
    if (strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0 &&
        !function(NativePath(entry->d_name))) {
      return;
    }
  }
#else
  namespace fs = std::filesystem;
  for (auto it = fs::directory_iterator(path, ec); !ec && it != fs::directory_iterator();
       it.increment(ec)) {
    if (!function(it->path().filename().native())) {
      break;
    }
  }
#endif
}

/// A directory whose contents are being removed
struct Level {
  size_t remaining{0};          ///< How many entries to try yet. So it comes to an end
                                ///< also if others are added all the time
  std::set<NativePath> skipped; ///< Entries that could not be removed
  bool complete{true};          ///< False if something else may be left
};
} // namespace

bool FileSystem::read_only_ = false;
bool FileSystem::grow_on_mount_ = true;

FileSystem::FileSystem()
    : espp::BaseComponent("FileSystem") {
  init();
}

std::string FileSystem::get_mount_point() {
#if defined(ESP_PLATFORM)
  return "/" + std::string{get_partition_label()};
#else
  // return the current working directory
  return std::filesystem::current_path().string();
#endif
}

std::filesystem::path FileSystem::get_root_path() {
#if defined(ESP_PLATFORM)
  return std::filesystem::path{get_mount_point()};
#else
  // get current working directory
  return std::filesystem::current_path();
#endif
}

size_t FileSystem::get_free_space() const {
#if defined(ESP_PLATFORM)
  size_t total, used;
  esp_littlefs_info(get_partition_label(), &total, &used);
  return total - used;
#else
  // use std::filesystem to get free space
  std::error_code ec;
  auto space = std::filesystem::space(get_root_path(), ec);
  if (ec) {
    return 0;
  }
  return space.free;
#endif
}

size_t FileSystem::get_total_space() const {
#if defined(ESP_PLATFORM)
  size_t total, used;
  esp_littlefs_info(get_partition_label(), &total, &used);
  return total;
#else
  // use std::filesystem to get total space
  std::error_code ec;
  auto space = std::filesystem::space(get_root_path(), ec);
  if (ec) {
    return 0;
  }
  return space.capacity;
#endif
}

size_t FileSystem::get_used_space() const {
#if defined(ESP_PLATFORM)
  size_t total, used;
  esp_littlefs_info(get_partition_label(), &total, &used);
  return used;
#else
  // use std::filesystem to get used space
  std::error_code ec;
  auto space = std::filesystem::space(get_root_path(), ec);
  if (ec) {
    return 0;
  }
  return space.capacity - space.free;
#endif
}

std::string FileSystem::human_readable(size_t bytes) {
  int i{};
  float mantissa = static_cast<float>(bytes);
  for (; mantissa >= 1024.0f; mantissa /= 1024.0f, ++i) {
  }
  mantissa = ceilf(mantissa * 10.0f) / 10.0f;
  return i == 0 ? fmt::format("{}", bytes) : fmt::format("{:.3f}{}", mantissa, "BKMGTPE"[i]);
}

std::string FileSystem::to_string(const std::filesystem::perms &perms) {
  namespace fs = std::filesystem;
  std::string result;
  result += (perms & fs::perms::owner_read) != fs::perms::none ? "r" : "-";
  result += (perms & fs::perms::owner_write) != fs::perms::none ? "w" : "-";
  result += (perms & fs::perms::owner_exec) != fs::perms::none ? "x" : "-";
  result += (perms & fs::perms::group_read) != fs::perms::none ? "r" : "-";
  result += (perms & fs::perms::group_write) != fs::perms::none ? "w" : "-";
  result += (perms & fs::perms::group_exec) != fs::perms::none ? "x" : "-";
  result += (perms & fs::perms::others_read) != fs::perms::none ? "r" : "-";
  result += (perms & fs::perms::others_write) != fs::perms::none ? "w" : "-";
  result += (perms & fs::perms::others_exec) != fs::perms::none ? "x" : "-";
  return result;
}

std::string FileSystem::to_string(time_t time) {
  std::tm tm = *std::localtime(&time);
  char buffer[80];
  std::strftime(buffer, sizeof(buffer), "%b %d %H:%M", &tm);
  return buffer;
}

std::string FileSystem::get_file_time_as_string(const std::filesystem::path &path) const {
  std::error_code ec;
  auto ftime = std::filesystem::last_write_time(path, ec);
  if (ec) {
    return "Jan 01 00:00";
  }
  // NOTE: std::chrono::system_clock::to_time_t is not implemented in ESP-IDF
  // auto cftime = std::chrono::system_clock::to_time_t(ftime);
  auto cftime = to_time_t(ftime);
  return to_string(cftime);
}

std::vector<std::filesystem::path> FileSystem::get_files_in_path(const std::filesystem::path &path,
                                                                 bool include_directories,
                                                                 bool recursive) {
  std::error_code ec;
  return get_files_in_path(path, include_directories, recursive, ec);
}

std::vector<std::filesystem::path> FileSystem::get_files_in_path(const std::filesystem::path &path,
                                                                 bool include_directories,
                                                                 bool recursive,
                                                                 std::error_code &ec) {
  namespace fs = std::filesystem;
  auto file_status = fs::status(path, ec);
  if (ec) {
    // e.g. the path does not exist
    logger_.error("Failed to get status for path: {}: {}", path.string(), ec.message());
    return {};
  }
  if (!fs::is_directory(file_status)) {
    logger_.error("Path is not a directory: {}", path.string());
    ec = std::make_error_code(std::errc::not_a_directory);
    return {};
  }
  std::vector<std::filesystem::path> files;
  // the first error listing a subdirectory (when recursive): the rest of the
  // listing goes on
  std::error_code first_error;
  // add one entry of the directory (and, if recursive, its contents)
  auto add_entry = [&](const fs::path &file_path) {
    std::error_code status_ec;
    auto entry_status = fs::status(file_path, status_ec);
    if (status_ec) {
      // e.g. a dangling symbolic link: list the entry itself
      entry_status = fs::symlink_status(file_path, status_ec);
      if (status_ec) {
        logger_.warn("Failed to get status for file: {}", file_path.string());
      }
    }
    if (fs::is_directory(entry_status)) {
      if (include_directories) {
        files.push_back(file_path);
      }
      if (recursive) {
        std::error_code sub_ec;
        auto sub_files = get_files_in_path(file_path, include_directories, recursive, sub_ec);
        files.insert(files.end(), sub_files.begin(), sub_files.end());
        if (sub_ec && !first_error) {
          first_error = sub_ec;
        }
      }
    } else {
      files.push_back(file_path);
    }
  };
#if defined(ESP_PLATFORM)
  // NOTE: we cannot use std::filesystem::directory_iterator because it is not implemented in
  // esp-idf
  const Directory directory(opendir(path.c_str()));
  if (!directory) {
    ec = std::error_code(errno, std::generic_category());
    logger_.error("Failed to open directory: {}: {}", path.string(), ec.message());
    return {};
  }
  struct dirent *entry;
  while ((entry = readdir(directory.get())) != nullptr) {
    // skip the current and parent directories
    if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0) {
      continue;
    }
    add_entry(fs::path{path} / entry->d_name);
  }
#else
  // the non-throwing overloads: e.g. a directory without read permission is
  // an error, not an exception
  for (auto it = fs::directory_iterator(path, ec); !ec && it != fs::directory_iterator();
       it.increment(ec)) {
    add_entry(it->path());
  }
  if (ec) {
    logger_.error("Failed to list directory: {}: {}", path.string(), ec.message());
    return files;
  }
#endif
  ec = first_error;
  return files;
}

bool FileSystem::remove(const std::filesystem::path &path, std::error_code &ec) {
  logger_.debug("Removing path: {}", path.string());
  namespace fs = std::filesystem;
  // the status of the path itself, not following a symbolic link: a link is
  // removed (never the contents of the directory it points to), and a
  // dangling link can be removed
  auto file_status = fs::symlink_status(path, ec);
  if (ec) {
    // e.g. the path does not exist
    logger_.info("Failed to get status for path: {}: {}", path.string(), ec.message());
    return false;
  }
  if (fs::is_directory(file_status)) {
    if (!remove_contents(path, ec)) {
      logger_.error("Failed to remove contents of directory: {}", path.string());
      return false;
    }
    return remove_directory(path, ec);
  } else {
    return remove_file(path, ec);
  }
}

bool FileSystem::remove_file(const std::filesystem::path &path, std::error_code &ec) {
  logger_.debug("Removing file: {}", path.string());
#if defined(ESP_PLATFORM)
  if (unlink(path.c_str()) != 0) {
    ec = std::error_code(errno, std::generic_category());
    return false;
  }
  ec.clear();
  return true;
#else
  if (!std::filesystem::remove(path, ec) && !ec) {
    // it did not exist (as unlink() reports it)
    ec = std::make_error_code(std::errc::no_such_file_or_directory);
  }
  return !ec;
#endif
}

bool FileSystem::remove_directory(const std::filesystem::path &path, std::error_code &ec) {
  logger_.debug("Removing directory: {}", path.string());
#if defined(ESP_PLATFORM)
  if (rmdir(path.c_str()) != 0) {
    ec = std::error_code(errno, std::generic_category());
    return false;
  }
  ec.clear();
  return true;
#else
  if (!std::filesystem::remove(path, ec) && !ec) {
    // it did not exist (as rmdir() reports it)
    ec = std::make_error_code(std::errc::no_such_file_or_directory);
  }
  return !ec;
#endif
}

bool FileSystem::remove_contents(const std::filesystem::path &path, std::error_code &ec) {
  logger_.debug("Removing contents of directory: {}", path.string());
  namespace fs = std::filesystem;
  auto file_status = fs::status(path, ec);
  if (ec) {
    // e.g. the path does not exist
    logger_.info("Failed to get status for path: {}: {}", path.string(), ec.message());
    return false;
  }
  if (!fs::is_directory(file_status)) {
    logger_.error("Path is not a directory: {}", path.string());
    ec = std::make_error_code(std::errc::not_a_directory);
    return false;
  }
  // Not by recursion, as directories can be in each other deeper than the stack of a task
  // allows, and not with a list of all names, as there can be more than fit into memory:
  // some files at a time, or one directory
  static constexpr size_t MAX_FILES = 32;
#if defined(ESP_PLATFORM)
  static constexpr size_t MAX_SKIPPED = 32;
#else
  static constexpr size_t MAX_SKIPPED = std::numeric_limits<size_t>::max();
#endif
#if defined(_WIN32)
  // "C:" is the current directory of a drive, but what follows "C:\\" is in its root
  NativePath current = fs::absolute(path, ec).native();
  if (ec) {
    return false;
  }
#else
  NativePath current = path.native();
#endif
  std::vector<Level> levels;
  std::error_code first_error;
  const auto report = [&](const std::error_code &error) {
    if (!first_error) {
      first_error = error;
    }
  };
  // Leave the current level, although there may be something in it
  const auto give_up = [&](const std::error_code &error) {
    levels.back().complete = false;
    report(error);
  };
  // Do not try an entry of the current level again
  const auto skip = [&](const NativePath &name) {
    levels.back().skipped.insert(name);
    if (levels.back().skipped.size() > MAX_SKIPPED) {
      give_up(std::make_error_code(std::errc::directory_not_empty));
    }
  };
  // After trying to remove an entry of the current level. (If it does not exist, it was
  // removed by someone else since it was listed)
  const auto check = [&](const NativePath &name) {
    if (ec && ec != std::errc::no_such_file_or_directory) {
      logger_.error("Failed to remove: {}: {}", fs::path(current + SEPARATOR + name).string(),
                    ec.message());
      report(ec);
      skip(name);
    }
  };
  // List the current level, which does not have to exist any more either
  const auto list = [&](const auto &function) {
    for_each_name(current, function, ec);
    if (ec && ec != std::errc::no_such_file_or_directory) {
      // e.g. the directory cannot be read: its contents are unknown
      logger_.error("Failed to list directory: {}: {}", fs::path(current).string(), ec.message());
      give_up(ec);
    }
  };
  const auto enter = [&]() {
    levels.emplace_back();
    size_t count = 0;
    list([&count](const NativePath &) {
      count++;
      return true;
    });
    levels.back().remaining = count + count / 2 + 100; // some more, for what others add
  };
  enter();
  while (true) {
    auto &level = levels.back();
    std::vector<NativePath> files;
    NativePath directory;
    if (level.complete) {
      list([&](const NativePath &name) {
        if (level.skipped.contains(name)) {
          return true;
        }
        // (not following a symbolic link, which is removed itself)
        std::error_code status_ec;
        if (fs::is_directory(fs::symlink_status(current + SEPARATOR + name, status_ec))) {
          directory = name;
          return false;
        }
        files.push_back(name);
        return files.size() < MAX_FILES;
      });
    }
    const size_t count = files.size() + (directory.empty() ? 0 : 1);
    if (level.complete && count > level.remaining) {
      // others add entries all the time
      give_up(std::make_error_code(std::errc::directory_not_empty));
    }
    if (level.complete && count > 0) {
      level.remaining -= count;
      for (const auto &file : files) {
        remove_file(current + SEPARATOR + file, ec);
        check(file);
      }
      if (!directory.empty() && level.complete) {
        current += SEPARATOR + directory;
        enter();
      }
      continue;
    }
    // this level is done
    const bool complete = level.complete;
    levels.pop_back();
    if (levels.empty()) {
      break; // the directory itself stays
    }
    const auto end = current.rfind(SEPARATOR);
    const NativePath name = current.substr(end + 1);
    if (complete) {
      remove_directory(current, ec);
    }
    current.resize(end);
    if (complete) {
      check(name);
    } else {
      skip(name); // the reason was reported
    }
  }
  ec = first_error;
  return !ec;
}

std::string FileSystem::file_entry_string(const std::filesystem::path &file_path,
                                          const ListConfig &config, const std::string &prefix) {
  std::string result = "";
  // use the config to determine output
  std::error_code ec;
  namespace fs = std::filesystem;
  auto file_status = fs::status(file_path, ec);
  if (ec) {
    logger_.warn("Failed to get status for file: {}", file_path.string());
  }
  if (config.type) {
    if (fs::is_directory(file_status)) {
      result += "d";
    } else if (fs::is_regular_file(file_status)) {
      result += "-";
    } else {
      result += "?";
    }
  }
  if (config.permissions) {
    auto perms = file_status.permissions();
    result += to_string(perms);
    result += " ";
  }
  if (config.number_of_links) {
    const auto count = fs::hard_link_count(file_path, ec);
    result += std::to_string(ec ? 1 : count) + " ";
  }
  if (config.owner) {
    // NOTE std::filesystem has no way to get file owner
    result += "owner ";
  }
  if (config.group) {
    // NOTE std::filesystem has no way to get file group
    result += "group ";
  }
  if (config.size) {
    if (fs::is_regular_file(file_status)) {
      const auto size = fs::file_size(file_path, ec);
      result += fmt::format("{:>8} ", human_readable(ec ? 0 : size));
    } else {
      result += fmt::format("{:>8} ", "");
    }
  }
  if (config.date_time) {
    result += fmt::format("{:>12} ", get_file_time_as_string(file_path));
  }
  std::string relative_name = (prefix.size() ? (prefix + "/") : "") + file_path.filename().string();
  result += relative_name;
  result += "\r\n";

  return result;
}

std::string FileSystem::list_directory(const std::string &path, const ListConfig &config,
                                       const std::string &prefix) {
  std::string result;
  list_directory(
      path, config,
      [&result](const std::string &entry) {
        result += entry;
        return true;
      },
      prefix);
  return result;
}

bool FileSystem::list_directory(const std::string &path, const ListConfig &config,
                                const std::function<bool(const std::string &)> &on_entry,
                                const std::string &prefix) {
  namespace fs = std::filesystem;
  const auto add = [&](const fs::path &file_path) {
    if (!on_entry(file_entry_string(file_path, config, prefix))) {
      return false;
    }
    std::error_code ec;
    if (config.recursive && fs::is_directory(fs::status(file_path, ec))) {
      const std::string relative_name =
          (prefix.size() ? prefix + "/" : "") + file_path.filename().string();
      return list_directory(file_path.string(), config, on_entry, relative_name);
    }
    return true;
  };
#if defined(ESP_PLATFORM)
  const Directory directory(opendir(path.c_str()));
  if (!directory) {
    return true;
  }
  struct dirent *entry;
  while ((entry = readdir(directory.get())) != nullptr) {
    // skip the current and parent directories
    if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0) {
      continue;
    }
    if (!add(fs::path{path} / entry->d_name)) {
      return false;
    }
  }
#else
  // the overloads that do not throw: the directory, or an entry, may be gone meanwhile
  std::error_code ec;
  for (auto it = fs::directory_iterator(path, ec); !ec && it != fs::directory_iterator();
       it.increment(ec)) {
    if (!add(it->path())) {
      return false;
    }
  }
#endif
  return true;
}

void FileSystem::init() {
#if defined(ESP_PLATFORM)
  logger_.debug("Initializing file system");
  esp_err_t err;

  // Initialize LittleFS. (The mount point string must outlive the
  // registration call: c_str() of the temporary get_mount_point() returns
  // dangles as soon as `conf` is initialized.)
  const std::string mount_point = get_mount_point();
  esp_vfs_littlefs_conf_t conf = {
      .base_path = mount_point.c_str(),
      .partition_label = get_partition_label(),
      .partition = nullptr,           // use partition label
      .format_if_mount_failed = true, // format if mounting fails
      .read_only = read_only_,
      .dont_mount = false, // mount the filesystem after initialization
      .grow_on_mount = grow_on_mount_,
  };
  err = esp_vfs_littlefs_register(&conf);
  switch (err) {
  case ESP_OK:
    logger_.debug("LittleFS initialized");
    break;
  case ESP_ERR_NOT_FOUND:
    logger_.error("Failed to find partition with label '{}'", get_partition_label());
    break;
  case ESP_FAIL:
    logger_.error("Failed to mount or format filesystem");
    break;
  case ESP_ERR_INVALID_STATE:
    logger_.error("Failed to initialize LittleFS, invalid state");
    break;
  default:
    logger_.error("Failed to initialize LittleFS, unknown error");
    break;
  }
  // NOTE: this will raise an exception if the LittleFS is not initialized
  ESP_ERROR_CHECK(err);

  // Create root directory
  std::filesystem::path root_path = get_root_path();
  if (!std::filesystem::exists(root_path)) {
    logger_.debug("Creating root directory");
    std::filesystem::create_directory(root_path);
  }
#else
  logger_.debug("Not on ESP platform, no need to initialize file system");
#endif
}
