// Host tests of espp::FileSystem's listing and removal. On a host FileSystem
// works on the host's file system, so each test works in its own scratch
// directory under the system's temporary directory. From the repository root:
//   ./run_host_tests.sh file_system_host_test

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>

#include <doctest/doctest.h>

#include "file_system.hpp"

namespace fs = std::filesystem;

namespace {

// A scratch directory, removed (with everything in it) when the test ends.
struct ScratchDir {
  fs::path path;
  ScratchDir() {
    auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path = fs::temp_directory_path() / ("espp_file_system_test_" + std::to_string(stamp));
    fs::create_directories(path);
  }
  ~ScratchDir() {
    std::error_code ec;
    // a test may have left a directory without permissions
    for (auto it = fs::recursive_directory_iterator(path, ec);
         !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
      if (it->is_directory(ec) && !it->is_symlink(ec)) {
        fs::permissions(it->path(), fs::perms::owner_all, fs::perm_options::add, ec);
      }
    }
    fs::remove_all(path, ec);
  }
};

void write_file(const fs::path &path) { std::ofstream(path) << "contents"; }

// Make a symbolic link to a directory, false if the host does not allow it
// (e.g. Windows without the privilege).
bool make_directory_symlink(const fs::path &target, const fs::path &link) {
  std::error_code ec;
  fs::create_directory_symlink(target, link, ec);
  if (ec) {
    MESSAGE("cannot create symbolic links here (" << ec.message() << "): skipped");
    return false;
  }
  return true;
}

} // namespace

TEST_CASE("remove deletes a directory tree") {
  ScratchDir scratch;
  auto dir = scratch.path / "tree";
  fs::create_directories(dir / "sub" / "subsub");
  write_file(dir / "a.txt");
  write_file(dir / "sub" / "b.txt");
  write_file(dir / "sub" / "subsub" / "c.txt");

  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK(file_system.remove(dir, ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(dir));
}

TEST_CASE("remove deletes directories that are in each other deeply, and what is beside them") {
  ScratchDir scratch;
  const auto dir = scratch.path / "tree";
  auto deep = dir;
  for (int i = 0; i < 60; i++) {
    fs::create_directories(deep / "empty");
    std::ofstream(deep / "file.txt") << i;
    deep /= "d";
  }
  fs::create_directories(deep);
  std::ofstream(scratch.path / "keep.txt") << "kept";
  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK(file_system.remove_contents(dir, ec));
  CHECK_FALSE(ec);
  CHECK(fs::is_empty(dir));
  CHECK(file_system.remove(dir, ec));
  CHECK_FALSE(fs::exists(dir));
  CHECK(fs::exists(scratch.path / "keep.txt"));
}

TEST_CASE("remove deletes directories with many entries") {
  ScratchDir scratch;
  const auto dir = scratch.path / "many";
  fs::create_directories(dir);
  for (int i = 0; i < 300; i++) {
    if (i % 3 == 0) {
      fs::create_directories(dir / ("sub" + std::to_string(i)) / "deep");
      write_file(dir / ("sub" + std::to_string(i)) / "file.txt");
    } else {
      write_file(dir / ("file" + std::to_string(i)));
    }
  }
  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK(file_system.remove(dir, ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(dir));
}

#if !defined(_WIN32) // where an entry that is in use cannot be removed
TEST_CASE("remove_contents can be called by two threads for the same directory") {
  ScratchDir scratch;
  const auto dir = scratch.path / "shared";
  auto &file_system = espp::FileSystem::get();
  for (int round = 0; round < 20; round++) {
    for (int i = 0; i < 60; i++) {
      fs::create_directories(dir / ("sub" + std::to_string(i % 20)));
      write_file(dir / ("sub" + std::to_string(i % 20)) / ("file" + std::to_string(i)));
    }
    // what the other one has removed is not an error
    std::error_code ec1, ec2;
    bool ok1 = false;
    std::thread other([&] { ok1 = file_system.remove_contents(dir, ec1); });
    const bool ok2 = file_system.remove_contents(dir, ec2);
    other.join();
    CHECK(ok1);
    CHECK(ok2);
    CHECK(fs::is_empty(dir));
  }
}

TEST_CASE("remove_contents comes to an end if entries are added all the time") {
  ScratchDir scratch;
  const auto dir = scratch.path / "busy";
  fs::create_directories(dir);
  write_file(dir / "file");
  std::atomic<bool> stop{false};
  std::thread other([&] {
    for (int i = 0; !stop; i++) {
      write_file(dir / ("new" + std::to_string(i)));
    }
  });
  std::error_code ec;
  const bool ok = espp::FileSystem::get().remove_contents(dir, ec);
  stop = true;
  other.join();
  CHECK(ok == !ec); // depends on who is faster
}

TEST_CASE("remove_contents tells if something cannot be removed, and removes the rest") {
  ScratchDir scratch;
  const auto dir = scratch.path / "mixed";
  fs::create_directories(dir / "locked");
  for (int i = 0; i < 100; i++) {
    write_file(dir / "locked" / std::to_string(i));
    write_file(dir / std::to_string(i));
  }
  fs::permissions(dir / "locked", fs::perms::owner_read | fs::perms::owner_exec);
  std::error_code probe;
  fs::remove(dir / "locked" / "0", probe);
  std::error_code ec;
  const bool ok = espp::FileSystem::get().remove_contents(dir, ec);
  const bool is_locked_there = fs::exists(dir / "locked");
  if (is_locked_there) {
    fs::permissions(dir / "locked", fs::perms::owner_all);
  }
  if (probe) { // (root can remove all of it)
    CHECK_FALSE(ok);
    CHECK(ec == std::errc::permission_denied);
    CHECK(is_locked_there);
    CHECK(fs::exists(dir / "locked" / "99"));
  }
  fs::remove_all(dir / "locked");
  CHECK(fs::is_empty(dir));
}
#endif

TEST_CASE("list_directory gives one entry after the other, and can be stopped") {
  ScratchDir scratch;
  fs::create_directories(scratch.path / "sub");
  for (int i = 0; i < 20; i++)
    write_file(scratch.path / "sub" / (std::to_string(i) + ".txt"));
  auto &file_system = espp::FileSystem::get();
  for (const bool recursive : {false, true}) {
    const espp::FileSystem::ListConfig config{.recursive = recursive};
    const auto all = file_system.list_directory(scratch.path.string(), config);
    std::string collected;
    int entries = 0;
    CHECK(file_system.list_directory(scratch.path.string(), config, [&](const std::string &entry) {
      collected += entry;
      entries++;
      return true;
    }));
    CHECK(collected == all);
    CHECK(entries == (recursive ? 21 : 1));
    int before_stop = 0;
    CHECK(file_system.list_directory(scratch.path.string(), config, [&](const std::string &) {
      return ++before_stop < 3;
    }) != recursive);
    CHECK(before_stop == (recursive ? 3 : 1));
  }
}

TEST_CASE("list_directory does not throw, whatever is in the directory") {
  ScratchDir scratch;
  auto &file_system = espp::FileSystem::get();
  const espp::FileSystem::ListConfig config{};
  CHECK_NOTHROW(file_system.list_directory((scratch.path / "missing").string(), config));
  std::ofstream(scratch.path / "a.txt") << "aaa";
  std::error_code ec;
  fs::create_symlink("nowhere", scratch.path / "dangling", ec);
  std::string list;
  CHECK_NOTHROW(list = file_system.list_directory(scratch.path.string(), config));
  CHECK(list.find("a.txt") != std::string::npos);
  CHECK((ec || list.find("dangling") != std::string::npos));
}

TEST_CASE("remove of a missing path fails with ec set") {
  ScratchDir scratch;
  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK_FALSE(file_system.remove(scratch.path / "missing", ec));
  CHECK(ec);
  ec.clear();
  CHECK_FALSE(file_system.remove_contents(scratch.path / "missing", ec));
  CHECK(ec);
}

TEST_CASE("remove_contents of a file fails with not_a_directory") {
  ScratchDir scratch;
  write_file(scratch.path / "file.txt");
  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK_FALSE(file_system.remove_contents(scratch.path / "file.txt", ec));
  CHECK(ec == std::errc::not_a_directory);
  CHECK(fs::exists(scratch.path / "file.txt"));
}

TEST_CASE("remove of a symbolic link to a directory removes only the link") {
  ScratchDir scratch;
  auto outside = scratch.path / "outside";
  fs::create_directories(outside);
  write_file(outside / "keep.txt");
  auto dir = scratch.path / "tree";
  fs::create_directories(dir);
  write_file(dir / "a.txt");
  if (!make_directory_symlink(outside, dir / "link")) {
    return;
  }

  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  // the link itself
  CHECK(file_system.remove(dir / "link", ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(fs::symlink_status(dir / "link")));
  CHECK(fs::exists(outside / "keep.txt"));

  // a link inside a directory being removed
  REQUIRE(make_directory_symlink(outside, dir / "link"));
  CHECK(file_system.remove(dir, ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(dir));
  CHECK(fs::exists(outside / "keep.txt"));
}

TEST_CASE("remove of a dangling symbolic link removes it") {
  ScratchDir scratch;
  auto dir = scratch.path / "tree";
  fs::create_directories(dir);
  auto target = scratch.path / "gone";
  fs::create_directories(target);
  if (!make_directory_symlink(target, dir / "dangling")) {
    return;
  }
  fs::remove(target);
  REQUIRE(fs::is_symlink(fs::symlink_status(dir / "dangling")));

  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  // listed (as a file) even though its target is gone
  auto files = file_system.get_files_in_path(dir, true, false, ec);
  CHECK_FALSE(ec);
  REQUIRE(files.size() == 1);
  CHECK(files[0] == dir / "dangling");

  // the link itself
  CHECK(file_system.remove(dir / "dangling", ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(fs::symlink_status(dir / "dangling")));

  // a link inside a directory whose contents are being removed
  REQUIRE(make_directory_symlink(target, dir / "dangling"));
  CHECK(file_system.remove_contents(dir, ec));
  CHECK_FALSE(ec);
  CHECK(fs::exists(dir));
  CHECK(fs::is_empty(dir));
}

TEST_CASE("get_files_in_path reports a missing path or a file in ec") {
  ScratchDir scratch;
  write_file(scratch.path / "file.txt");
  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  CHECK(file_system.get_files_in_path(scratch.path / "missing", true, false, ec).empty());
  CHECK(ec);
  ec.clear();
  CHECK(file_system.get_files_in_path(scratch.path / "file.txt", true, false, ec).empty());
  CHECK(ec == std::errc::not_a_directory);
  ec = std::make_error_code(std::errc::io_error);
  auto files = file_system.get_files_in_path(scratch.path, true, false, ec);
  CHECK_FALSE(ec);
  CHECK(files.size() == 1);
}

TEST_CASE("remove of a directory that cannot be read fails with ec set") {
  ScratchDir scratch;
  auto dir = scratch.path / "tree";
  auto locked = dir / "locked";
  fs::create_directories(locked);
  write_file(locked / "a.txt");
  fs::permissions(locked, fs::perms::none);
  // e.g. running as root, or on Windows: permissions do not stop reading
  std::error_code probe;
  fs::directory_iterator(locked, probe);
  if (!probe) {
    MESSAGE("a directory without permissions can still be read here: skipped");
    return;
  }

  auto &file_system = espp::FileSystem::get();
  std::error_code ec;
  // the non-throwing listing: an error, not an exception
  bool removed = true;
  CHECK_NOTHROW(removed = file_system.remove(dir, ec));
  CHECK_FALSE(removed);
  CHECK(ec);
  ec.clear();
  CHECK_NOTHROW(removed = file_system.remove_contents(dir, ec));
  CHECK_FALSE(removed);
  CHECK(ec);
  ec.clear();
  CHECK(file_system.get_files_in_path(locked, true, false, ec).empty());
  CHECK(ec);
  // recursive: the unreadable subdirectory is skipped, the rest listed
  write_file(dir / "b.txt");
  ec.clear();
  auto files = file_system.get_files_in_path(dir, true, true, ec);
  CHECK(ec);
  CHECK(files.size() == 2); // locked and b.txt
}
