// Copyright 2026, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Authors: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#ifndef UTIL_BLOCKREADER_H_
#define UTIL_BLOCKREADER_H_

#include <algorithm>
#include <atomic>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace util {

class BlockReaderBase {
 public:
  BlockReaderBase();
  ~BlockReaderBase();

  BlockReaderBase(const BlockReaderBase&) = delete;
  BlockReaderBase& operator=(const BlockReaderBase&) = delete;

  BlockReaderBase(BlockReaderBase&& o);
  BlockReaderBase& operator=(BlockReaderBase&& o);

  bool isOpen() const { return _fd >= 0; }

 protected:
  void openFile(const std::string& fname, size_t off);
  void closeFile();

  // wrapper around preadAll with error messages
  void readBytes(void* buf, size_t count, size_t pos) const;

  std::atomic<size_t> _openProgress{0};

 private:
  int _fd;
  size_t _off;
};

template <typename T>
class BlockReader;

template <typename T>
class IndexedBlockReader;

template <typename T>
class BlockReaderCursor {
 public:
  typedef T value_type;

  explicit BlockReaderCursor(const BlockReader<T>* reader);

  size_t size() const;
  T at(size_t i);

 protected:
  void load(size_t block);

  const BlockReader<T>* _reader;
  std::vector<T> _buf;
  size_t _bufStart;
  size_t _bufEnd;
};

template <typename T>
class IndexedBlockReaderCursor : public BlockReaderCursor<T> {
 public:
  explicit IndexedBlockReaderCursor(const IndexedBlockReader<T>* reader);

  template <typename K>
  size_t lowerBound(size_t i, const K& key);

 private:
  const IndexedBlockReader<T>* _ireader;
};

// simple file reader which offers a cursor providing at(), reading blocks of
// size blockSize
template <typename T>
class BlockReader : public BlockReaderBase {
 public:
  static const size_t DEFAULT_BLOCK_SIZE = 4096;

  BlockReader() : BlockReader(DEFAULT_BLOCK_SIZE) {}
  explicit BlockReader(size_t blockSize)
      : _size(0), _blockSize(std::max<size_t>(1, blockSize)) {}

  BlockReader(BlockReader&& o) = default;
  BlockReader& operator=(BlockReader&& o) = default;

  void open(const std::string& fname, size_t off, size_t num);
  void close();

  size_t size() const { return _size; }
  size_t blockSize() const { return _blockSize; }
  size_t openProgress() const { return _size; }

  // read num elements starting at first directly into out (no buffernig)
  void read(size_t first, size_t num, T* out) const;

  BlockReaderCursor<T> cursor() const { return Cursor(this); }

  // for convenience
  typedef BlockReaderCursor<T> Cursor;

 protected:
  size_t _size;

 private:
  friend class BlockReaderCursor<T>;

  size_t _blockSize;
};

// block reader which builds an index of the first element of
// each block on open, used for faster lowerbound()
template <typename T>
class IndexedBlockReader : public BlockReader<T> {
 public:
  IndexedBlockReader() : BlockReader<T>() {}
  explicit IndexedBlockReader(size_t blockSize) : BlockReader<T>(blockSize) {}

  IndexedBlockReader(IndexedBlockReader&& o) = default;
  IndexedBlockReader& operator=(IndexedBlockReader&& o) = default;

  // this opens and builds a lookup index with blocks of size blockSize
  void open(const std::string& fname, size_t off, size_t num);
  void close();

  const std::vector<T>& index() const { return _idx; }
  size_t openProgress() const { return this->_openProgress; }

  IndexedBlockReaderCursor<T> cursor() const { return Cursor(this); }

  // for convenience
  typedef IndexedBlockReaderCursor<T> Cursor;

 private:
  std::vector<T> _idx;
};

#include "util/BlockReader.tpp"

}  // namespace util

#endif  // UTIL_BLOCKREADER_H_
