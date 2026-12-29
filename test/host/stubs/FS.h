/* File system in RAM, see Arduino.h */
#pragma once
#include <Arduino.h>
#include <map>
#include <memory>
#include <vector>

// The sensors must not be used by the other core while flash memory is written, see SensorAccess in src/sensors.h
inline void checkFlashWrite() {
  if (sensorAccessMutex.count > 0) return;
  fprintf(stderr, "flash memory is written without SensorAccess\n");
  abort();
}

class File : public Stream {
public:
  std::shared_ptr<std::string> data;
  std::string path;
  size_t pos = 0;
  operator bool() const { return (bool)data; }
  size_t write(uint8_t c) override { checkFlashWrite(); data->push_back((char)c); return 1; }
  using Print::write;
  int available() override { return data ? (int)(data->size() - pos) : 0; }
  int read() override { return pos < data->size() ? (uint8_t)(*data)[pos++] : -1; }
  size_t read(uint8_t *b, size_t n) { size_t i = 0; while (i < n && pos < data->size()) b[i++] = (*data)[pos++]; return i; }
  size_t readBytes(char *b, size_t n) { return read((uint8_t *)b, n); }
  size_t position() const { return pos; }
  size_t size() const { return data->size(); }
  const char *name() const { return path.c_str(); }
  const char *fullName() const { return path.c_str(); }
  void close() { data.reset(); }
};

struct FSInfo { size_t totalBytes, usedBytes, blockSize, pageSize, maxOpenFiles, maxPathLength; };

class Dir;
class FS {
public:
  std::map<std::string, std::shared_ptr<std::string>> files;
  bool begin() { return true; }
  bool format() { files.clear(); return true; }
  bool exists(const char *p) { return files.count(p) > 0; }
  File open(const char *p, const char *mode) {
    File f;
    if (*mode != 'r') checkFlashWrite();
    if (*mode == 'w') files[p] = std::make_shared<std::string>();
    if (files.count(p)) { f.data = files[p]; f.path = p; if (*mode == 'a') f.pos = f.data->size(); }
    return f;
  }
  bool remove(const char *p) { checkFlashWrite(); return files.erase(p) > 0; }
  bool remove(const String &p) { return remove(p.c_str()); }
  bool rename(const char *a, const char *b) { checkFlashWrite(); if (!files.count(a)) return false; files[b] = files[a]; files.erase(a); return true; }
  bool mkdir(const char *) { return true; }
  bool rmdir(const char *) { return true; }
  bool info(FSInfo &i) { i = FSInfo(); i.totalBytes = 1048576; for (auto &f : files) i.usedBytes += f.second->size(); return true; }
  Dir openDir(const char *p);
  Dir openDir(const String &p);
};

class Dir {
public:
  std::string prefix;
  FS *fs = nullptr;
  std::vector<std::string> names;
  int index = -1;
  bool next() { return ++index < (int)names.size(); }
  String fileName() { return String(names[index]); }
  std::string path() { return prefix + names[index]; }
  size_t fileSize() { return fs->files.count(path()) ? fs->files[path()]->size() : 0; }
  bool isFile() { return fs->files.count(path()) > 0; }
  bool isDirectory() { return !isFile(); }
  File openFile(const char *mode) { return fs->open(path().c_str(), mode); }
};

inline Dir FS::openDir(const char *p) {
  Dir d;
  d.fs = this;
  d.prefix = p;
  if (d.prefix.back() != '/') d.prefix += '/';
  for (auto &f : files) {
    if (f.first.rfind(d.prefix, 0) != 0) continue;
    std::string name = f.first.substr(d.prefix.size());
    name = name.substr(0, name.find('/'));
    if (std::find(d.names.begin(), d.names.end(), name) == d.names.end()) d.names.push_back(name);
  }
  return d;
}
inline Dir FS::openDir(const String &p) { return openDir(p.c_str()); }
extern FS LittleFS;
