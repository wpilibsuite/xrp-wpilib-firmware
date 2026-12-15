#pragma once

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <string>

struct File {
  std::string* data;
  size_t position = 0;
  size_t limit = std::string::npos;

  explicit operator bool() const { return data != nullptr; }
  size_t size() const { return data->size(); }
  int read() {
    if (position == size()) return -1;
    return static_cast<unsigned char>((*data)[position++]);
  }
  size_t write(const uint8_t* bytes, size_t length) {
    data->assign(reinterpret_cast<const char*>(bytes), std::min(limit, length));
    return size();
  }
  void close() { data = nullptr; }
};

struct TestLittleFS {
  std::string contents;
  bool exists = false;
  bool failWriteOpen = false;
  size_t writeLimit = std::string::npos;
  unsigned writeOpens = 0;

  File open(const char* path, const char* mode) {
    assert(std::string(path) == "/status.txt");
    if (*mode == 'w') {
      if (failWriteOpen) return {nullptr};
      ++writeOpens;
      exists = true;
      contents.clear();
    }
    return {exists ? &contents : nullptr, 0, writeLimit};
  }
};

inline TestLittleFS LittleFS;
