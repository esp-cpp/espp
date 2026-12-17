// Hardware tests of espp::FileSystem: LittleFS on the board's flash, in the
// data partition labelled CONFIG_ESPP_FILE_SYSTEM_PARTITION_LABEL (see
// test/hardware/partitions.csv; it is formatted on the first mount). The tests
// work in their own directory (kDir) and remove it again. The file system is a
// singleton that stays mounted. See test/hardware/README.md.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <vector>

#include <esp_heap_caps.h>
#include <esp_littlefs.h>
#include <esp_partition.h>
#include <sys/stat.h>
#include <unistd.h>

#include "file_system.hpp"

namespace fs = std::filesystem;

namespace {

constexpr const char *kDir = "espp_hw_test";

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

bool has_partition() {
  return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY,
                                  espp::FileSystem::get_partition_label()) != nullptr;
}

// The mounted file system, or nullptr (with a MESSAGE) when the app's partition
// table has no partition for it: FileSystem::get() would abort then.
espp::FileSystem *file_system() {
  if (!has_partition()) {
    MESSAGE("no data partition labelled '" << espp::FileSystem::get_partition_label()
                                           << "' in the partition table: skipped");
    return nullptr;
  }
  return &espp::FileSystem::get();
}

fs::path test_dir() { return espp::FileSystem::get_root_path() / kDir; }

// Creates an empty kDir and removes it (with its contents) when the test case
// ends, also when a REQUIRE stops it.
struct TestDir {
  espp::FileSystem &fs_;
  explicit TestDir(espp::FileSystem &f)
      : fs_(f) {
    std::error_code ec;
    if (fs::exists(test_dir(), ec))
      fs_.remove(test_dir(), ec); // leftovers of an aborted run
    REQUIRE(fs::create_directory(test_dir(), ec));
  }
  ~TestDir() {
    std::error_code ec;
    fs_.remove(test_dir(), ec);
  }
};

std::string pattern(size_t size, char seed) {
  std::string data(size, '\0');
  for (size_t i = 0; i < size; i++)
    data[i] = static_cast<char>((i * 7 + seed) & 0xff);
  return data;
}

void write_file(const fs::path &path, const std::string &data) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  REQUIRE(out.good());
  out.write(data.data(), data.size());
  out.close();
  REQUIRE(out.good());
}

std::string read_file(const fs::path &path) {
  std::ifstream in(path, std::ios::binary);
  REQUIRE(in.good());
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

} // namespace

TEST_CASE("the file system mounts LittleFS at /<partition label> (#992)") {
  auto *f = file_system();
  if (!f)
    return;
  const std::string label = espp::FileSystem::get_partition_label();
  // #992: the mount point passed to esp_vfs_littlefs_register was a dangling
  // pointer into a destroyed temporary string
  CHECK(espp::FileSystem::get_mount_point() == "/" + label);
  CHECK(esp_littlefs_mounted(label.c_str()));
  std::error_code ec;
  CHECK(fs::is_directory(espp::FileSystem::get_root_path(), ec));

  size_t total = 0, used = 0;
  REQUIRE(esp_littlefs_info(label.c_str(), &total, &used) == ESP_OK);
  MESSAGE("LittleFS '" << label << "': " << espp::FileSystem::human_readable(total) << " total, "
                       << espp::FileSystem::human_readable(used) << " used");
  CHECK(total > 0);
  CHECK(f->get_total_space() == total);
  CHECK(f->get_used_space() <= total);
  CHECK(f->get_free_space() == f->get_total_space() - f->get_used_space());

  // a file under the mount point really goes through the VFS to LittleFS
  TestDir dir(*f);
  const auto path = test_dir() / "probe.txt";
  write_file(path, "probe");
  struct stat st;
  REQUIRE(stat(path.c_str(), &st) == 0);
  CHECK(st.st_size == 5);
  CHECK(read_file(path) == "probe");
}

TEST_CASE("files can be written, read back, listed, sized and removed") {
  auto *f = file_system();
  if (!f)
    return;
  const size_t used_before = f->get_used_space();
  {
    TestDir dir(*f);
    std::error_code ec;

    // std::fstream and POSIX/newlib stdio both work on the mount
    const auto a = test_dir() / "a.bin";
    const auto data_a = pattern(10'000, 'a'); // several 4 KB blocks
    write_file(a, data_a);
    CHECK(fs::file_size(a, ec) == data_a.size());
    CHECK(read_file(a) == data_a);

    const auto b = test_dir() / "b.txt";
    FILE *file = std::fopen(b.c_str(), "w");
    REQUIRE(file != nullptr);
    if (file) {
      const int written = std::fputs("hello littlefs\n", file);
      const int closed = std::fclose(file);
      CHECK(written >= 0);
      CHECK(closed == 0);
    }
    CHECK(read_file(b) == "hello littlefs\n");

    // appending
    FILE *appended = std::fopen(b.c_str(), "a");
    REQUIRE(appended != nullptr);
    if (appended) {
      std::fputs("more\n", appended);
      std::fclose(appended);
    }
    CHECK(read_file(b) == "hello littlefs\nmore\n");

    // a sub directory
    const auto sub = test_dir() / "sub";
    REQUIRE(fs::create_directory(sub, ec));
    write_file(sub / "c.txt", "c");

    // the space used grows with the data
    const size_t used_with_files = f->get_used_space();
    MESSAGE("used space: " << used_before << " B before, " << used_with_files
                           << " B with the files");
    CHECK(used_with_files >= used_before + data_a.size());

    // listing
    auto files = f->get_files_in_path(test_dir());
    CHECK(files.size() == 2); // a.bin and b.txt; directories excluded
    auto all = f->get_files_in_path(test_dir(), true, true);
    CHECK(all.size() == 4); // a.bin, b.txt, sub, sub/c.txt
    CHECK(std::find(all.begin(), all.end(), sub / "c.txt") != all.end());
    const std::string listing =
        f->list_directory(test_dir(), espp::FileSystem::ListConfig{.recursive = true});
    CHECK(listing.find("a.bin") != std::string::npos);
    CHECK(listing.find("b.txt") != std::string::npos);
    CHECK(listing.find("sub/c.txt") != std::string::npos);

    // renaming
    const auto renamed = test_dir() / "renamed.bin";
    fs::rename(a, renamed, ec);
    CHECK_FALSE(ec);
    CHECK_FALSE(fs::exists(a, ec));
    CHECK(read_file(renamed) == data_a);

    // removing a file, then a directory with its contents
    CHECK(f->remove(b, ec));
    CHECK_FALSE(fs::exists(b, ec));
    CHECK(f->remove(sub, ec));
    CHECK_FALSE(fs::exists(sub, ec));
    CHECK(f->get_files_in_path(test_dir()).size() == 1);
  }
  std::error_code ec;
  CHECK_FALSE(fs::exists(test_dir(), ec));
  // the blocks are free again (allow for LittleFS metadata blocks moving)
  const size_t used_after = f->get_used_space();
  MESSAGE("used space after removing everything: " << used_after << " B");
  CHECK(used_after <= used_before + 2 * 4096);
}

TEST_CASE("missing paths are reported, not crashed on") {
  auto *f = file_system();
  if (!f)
    return;
  TestDir dir(*f);
  std::error_code ec;
  const auto missing = test_dir() / "missing";
  CHECK_FALSE(f->remove(missing, ec));
  ec.clear();
  CHECK(f->get_files_in_path(missing).empty());
  CHECK(f->list_directory(missing, {}).empty());
  FILE *missing_file = std::fopen(missing.c_str(), "r");
  CHECK(missing_file == nullptr);
  if (missing_file)
    std::fclose(missing_file);
  // a file is not a directory
  write_file(test_dir() / "file", "x");
  CHECK(f->get_files_in_path(test_dir() / "file").empty());
  CHECK(fs::exists(test_dir() / "file", ec));
}

TEST_CASE("remove_contents empties a directory, and fails on a file or a missing path") {
  auto *f = file_system();
  if (!f)
    return;
  TestDir dir(*f);
  std::error_code ec;

  // a regular file is not a directory: nothing is removed, and that is an
  // error (before the fix: true, with ec clear)
  const auto file = test_dir() / "file";
  write_file(file, "x");
  const bool file_result = f->remove_contents(file, ec);
  MESSAGE("remove_contents(<a file>): " << file_result << ", ec " << ec.value() << " ("
                                        << ec.message() << ")");
  CHECK_FALSE(file_result);
  CHECK(ec == std::errc::not_a_directory);
  CHECK(read_file(file) == "x");

  // a missing path: an error too (before the fix: true, with ec clear)
  ec.clear();
  const bool missing_result = f->remove_contents(test_dir() / "missing", ec);
  MESSAGE("remove_contents(<a missing path>): " << missing_result << ", ec " << ec.value() << " ("
                                                << ec.message() << ")");
  CHECK_FALSE(missing_result);
  CHECK(ec);

  // an empty directory: nothing to remove, which is fine
  const auto empty = test_dir() / "empty";
  REQUIRE(fs::create_directory(empty, ec));
  CHECK(f->remove_contents(empty, ec));
  CHECK_FALSE(ec);
  CHECK(fs::is_directory(empty, ec));

  // a directory with files and a sub directory: emptied, but kept
  const auto full = test_dir() / "full";
  REQUIRE(fs::create_directory(full, ec));
  write_file(full / "a.txt", "a");
  write_file(full / "b.txt", "b");
  REQUIRE(fs::create_directory(full / "sub", ec));
  write_file(full / "sub" / "c.txt", "c");
  CHECK(f->remove_contents(full, ec));
  CHECK_FALSE(ec);
  CHECK(fs::is_directory(full, ec));
  CHECK(f->get_files_in_path(full, true, true).empty());

  // remove() of a missing path fails with ec set
  CHECK_FALSE(f->remove(test_dir() / "missing", ec));
  CHECK(ec);
  // and of a file succeeds, clearing ec
  CHECK(f->remove(file, ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(fs::exists(file, ec));
}

TEST_CASE("many file operations do not leak heap or space") {
  auto *f = file_system();
  if (!f)
    return;
  TestDir dir(*f);
  const auto data = pattern(1500, 'z');
  auto cycle = [&](int i) {
    const auto path = test_dir() / ("f" + std::to_string(i % 8) + ".bin");
    write_file(path, data);
    CHECK(read_file(path) == data);
    std::error_code ec;
    CHECK(f->get_files_in_path(test_dir()).size() == 1);
    CHECK(f->remove(path, ec));
  };
  for (int i = 0; i < 5; i++) // warm up (newlib / VFS state that stays)
    cycle(i);
  const size_t heap_before = free_heap();
  const size_t used_before = f->get_used_space();
  for (int i = 0; i < 100; i++)
    cycle(i);
  const size_t heap_after = free_heap();
  const size_t used_after = f->get_used_space();
  MESSAGE("free heap before " << heap_before
                              << " B, after 100 write/read/list/remove cycles: " << heap_after
                              << " B; used space " << used_before << " -> " << used_after << " B");
  CHECK(heap_after + 256 >= heap_before);
  CHECK(used_after <= used_before + 2 * 4096);
}
