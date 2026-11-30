#pragma once

#include "FS.h"
#include <map>
#include <string>

enum OpenMode { FILE_READ, FILE_WRITE };

struct HostLittleFS {
  std::map<std::string, std::shared_ptr<fs::File::Bytes>> files;
  size_t capacity = 4096;
  unsigned readOpens = 0;

  bool begin(bool) { return true; }
  bool exists(const char* path) const { return files.count(path) != 0; }
  bool remove(const char* path) { return files.erase(path) != 0; }
  bool rename(const char* from, const char* to) {
    if (!exists(from)) return false;
    files[to] = files.at(from);
    return remove(from);
  }
  fs::File open(const char* path, OpenMode mode) {
    if (mode == FILE_WRITE) files[path] = std::make_shared<fs::File::Bytes>();
    else ++readOpens;
    return exists(path) ? fs::File(files.at(path)) : fs::File();
  }
  size_t totalBytes() const { return capacity; }
  size_t usedBytes() const {
    size_t used = 0;
    for (const auto& file : files) used += file.second->size();
    return used;
  }
};
extern HostLittleFS LittleFS;
