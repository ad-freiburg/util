// Copyright 2016, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Author: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#ifndef UTIL_GEO_DE9IMATRIX_H_
#define UTIL_GEO_DE9IMATRIX_H_

// hacky helper function for writing 16 bit binary constants prior to C++ 14
#define bit16_(x)                                                              \
  (((x & 0x0000000000000001) ? 1 : 0) + ((x & 0x0000000000000010) ? 2 : 0) +   \
   ((x & 0x0000000000000100) ? 4 : 0) + ((x & 0x0000000000001000) ? 8 : 0) +   \
   ((x & 0x0000000000010000) ? 16 : 0) + ((x & 0x0000000000100000) ? 32 : 0) + \
   ((x & 0x0000000001000000) ? 64 : 0) +                                       \
   ((x & 0x0000000010000000) ? 128 : 0) +                                      \
   ((x & 0x0000000100000000) ? 256 : 0) +                                      \
   ((x & 0x0000001000000000) ? 512 : 0) +                                      \
   ((x & 0x0000010000000000) ? 1024 : 0) +                                     \
   ((x & 0x0000100000000000) ? 2048 : 0) +                                     \
   ((x & 0x0001000000000000) ? 4096 : 0) +                                     \
   ((x & 0x0010000000000000) ? 8192 : 0) +                                     \
   ((x & 0x0100000000000000) ? 16384 : 0) +                                    \
   ((x & 0x1000000000000000) ? 32768 : 0))

#if __cplusplus >= 201402L
#define bit16(d) (0b##d)
#else
#define bit16(d) ((uint16_t)bit16_(0x##d))
#endif

#if __cplusplus >= 201402L
#define CONSTEXPR constexpr
#else
#define CONSTEXPR
#endif

#include <algorithm>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace util {
namespace geo {

const static uint16_t F = bit16(00);
const static uint16_t D0 = bit16(01);
const static uint16_t D1 = bit16(10);
const static uint16_t D2 = bit16(11);
const static uint16_t T = bit16(100);
const static uint16_t STAR = bit16(101);

class DE9IMatrix {
 public:
  DE9IMatrix() {}

  CONSTEXPR DE9IMatrix(const char* m) {
    if (!m) return;
    for (size_t i = 0; i < 8; i++) {
      if (!m[i]) return;
      if (m[i] == '0') _m |= (D0 << (i * 2));
      if (m[i] == '1') _m |= (D1 << (i * 2));
      if (m[i] == '2') _m |= (D2 << (i * 2));
    }
  }

  DE9IMatrix(const std::string& m) : DE9IMatrix(m.c_str()) {}

  DE9IMatrix(const uint16_t m) : _m(m) {}

  std::string toString() const {
    std::string ret = "FFFFFFFF2";
    for (size_t i = 0; i < 8; i++) {
      uint8_t v = (_m & (3 << (i * 2))) >> (i * 2);
      if (v == F) ret[i] = 'F';
      if (v == D0) ret[i] = '0';
      if (v == D1) ret[i] = '1';
      if (v == D2) ret[i] = '2';
    }
    return ret;
  }

  void setTo(size_t i, uint16_t v) {
    _m &= ~(D2 << (i * 2));
    _m |= (v << (i * 2));
  }

  uint16_t get(size_t i) const {
    uint16_t ret = _m & (D2 << (i * 2));
    return ret >> (i * 2);
  }

  void II(uint16_t v) { setTo(0, v); }
  void IB(uint16_t v) { setTo(1, v); }
  void IE(uint16_t v) { setTo(2, v); }
  void BI(uint16_t v) { setTo(3, v); }
  void BB(uint16_t v) { setTo(4, v); }
  void BE(uint16_t v) { setTo(5, v); }
  void EI(uint16_t v) { setTo(6, v); }
  void EB(uint16_t v) { setTo(7, v); }

  uint16_t II() const { return get(0); }
  uint16_t IB() const { return get(1); }
  uint16_t IE() const { return get(2); }
  uint16_t BI() const { return get(3); }
  uint16_t BB() const { return get(4); }
  uint16_t BE() const { return get(5); }
  uint16_t EI() const { return get(6); }
  uint16_t EB() const { return get(7); }

  DE9IMatrix transpose() const {
    DE9IMatrix ret;
    ret.II(II());
    ret.IB(BI());
    ret.IE(EI());
    ret.BI(IB());
    ret.BB(BB());
    ret.BE(EB());
    ret.EI(IE());
    ret.EB(BE());
    return ret;
  }

  DE9IMatrix& uniteRowGeoms(const DE9IMatrix& other) {
    for (size_t i = 0; i < 6; i++) {
      if (other.get(i) > get(i)) setTo(i, other.get(i));
    }
    for (size_t i = 6; i < 8; i++) {
      if (other.get(i) < get(i)) setTo(i, other.get(i));
    }
    return *this;
  }

  // set each entry to the maximum of this and other
  DE9IMatrix& elementwiseMax(const DE9IMatrix& other) {
    for (size_t i = 0; i < 8; i++) {
      if (other.get(i) > get(i)) setTo(i, other.get(i));
    }
    return *this;
  }

  // see https://en.wikipedia.org/wiki/DE-9IM
  bool disjoint() const { return !II() && !IB() && !BI() && !BB(); }
  bool contains() const { return II() && !EI() && !EB(); }
  bool covers() const {
    return (II() || IB() || BI() || BB()) && !EI() && !EB();
  }
  bool equals() const { return II() && !IE() && !BE() && !EI() && !EB(); }
  bool touches() const { return !II() && (IB() || BI() || BB()); }
  bool intersects() const { return !disjoint(); }
  bool within() const { return II() && !IE() && !BE(); }
  bool covered() const {
    return !IE() && !BE() && (II() || IB() || BI() || BB());
  }
  bool coveredBy() const { return covered(); }
  bool overlaps02() const { return II() && IE() && EI(); }

  bool overlaps1() const { return II() == D1 && IE() && EI(); }

  bool crosses0vs1() const { return II() && IE(); }
  bool crosses0vs2() const { return II() && IE(); }
  bool crosses1vs2() const { return II() && IE(); }
  bool crosses1vs0() const { return II() && EI(); }
  bool crosses2vs0() const { return II() && EI(); }
  bool crosses2vs1() const { return II() && EI(); }
  bool crosses1vs1() const { return II() == D0; }

  int16_t getMaxLeftDim() const {
    return static_cast<int16_t>(std::max(II(), std::max(IB(), IE()))) - 1;
  }

  int16_t getMaxRightDim() const {
    return static_cast<int16_t>(std::max(II(), std::max(BI(), EI()))) - 1;
  }

  bool overlaps() const {
    // see https://en.wikipedia.org/wiki/DE-9IM
    // dimensions must be equal!
    if (getMaxLeftDim() != getMaxRightDim()) return false;

    // otherwise, the overlaps depends on the dimension
    return getMaxLeftDim() == 1 ? overlaps1() : overlaps02();
  }

  bool crosses() const {
    // see https://en.wikipedia.org/wiki/DE-9IM
    int16_t l = getMaxLeftDim();
    int16_t r = getMaxRightDim();

    // result of crosses depends on the dimension pairing
    if (l == 0 && r == 1) return crosses0vs1();
    if (l == 0 && r == 2) return crosses0vs2();
    if (l == 1 && r == 0) return crosses1vs0();
    if (l == 1 && r == 1) return crosses1vs1();
    if (l == 1 && r == 2) return crosses1vs2();
    if (l == 2 && r == 0) return crosses2vs0();
    if (l == 2 && r == 1) return crosses2vs1();
    return false;
  }

  CONSTEXPR uint16_t getMatrix() const { return _m; }

 private:
  uint16_t _m = 0;
};

class DE9IMFilter {
 public:
  CONSTEXPR DE9IMFilter() : _dimLeft(DIM_ANY), _dimRight(DIM_ANY) {}

  CONSTEXPR DE9IMFilter(const char* m, size_t len = 12) : DE9IMFilter() {
    if (!m) return;

    size_t i = 0;
    for (; i < len && m[i] && m[i] != '@'; i++) {
      if (i < 8) {
        if (m[i] >= '0' && m[i] <= '2') {
          _equalityMask |= (D2 << (i * 2));
          _equalityValues |= ((m[i] - '0' + 1) << (i * 2));
        }
        if (m[i] == 'F' || m[i] == 'f') {
          _equalityMask |= (D2 << (i * 2));
        }
        if (m[i] == 'T' || m[i] == 't') {
          _trueMask |= (D2 << (i * 2));
        }
      } else if (i == 8) {
        if (m[i] == 'F' || m[i] == 'f') _eeVal = F;
        if (m[i] == '0') _eeVal = D0;
        if (m[i] == '1') _eeVal = D1;
        if (m[i] == '2') _eeVal = D2;
        if (m[i] == 'T' || m[i] == 't') _eeVal = T;
      }
    }

    if (i + 1 >= len || !m[i] || !m[i + 1]) return;
    if (m[i + 1] >= '0' && m[i + 1] <= '2') _dimLeft = m[i + 1] - '0';

    if (i + 2 >= len) return;
    if (m[i + 2] >= '0' && m[i + 2] <= '2') _dimRight = m[i + 2] - '0';
  }

  DE9IMFilter(const std::string& m) : DE9IMFilter(m.c_str()) {}

  bool matches(const DE9IMatrix a) const {
    if (_dimLeft != DIM_ANY && _dimLeft != a.getMaxLeftDim()) return false;
    if (_dimRight != DIM_ANY && _dimRight != a.getMaxRightDim()) return false;

    if (_eeVal == F || _eeVal == D0 || _eeVal == D1) return false;
    if ((a.getMatrix() & _equalityMask) != _equalityValues) return false;

    // the _trueMask has a 11 pair where matrix pair values have to be 01, 10
    // or 11. by shifting the trueMask'ed matrix to the right by 1, and or'ing
    // this shifted matrix with the original trueMask'ed matrix, we get a matrix
    // where the lower bit of each pair is 1 if the original pair had at least 1
    // bit set. To avoid an overflow of a set bit into an adjacent previously
    // unset pair, we then mask to only the lower bits (the overflow can only
    // happen into the upper bit). This gives as something we can directly
    // compare to the masked _trueMask

    if (_trueMask &&
        ((((a.getMatrix() & _trueMask) >> 1) | (a.getMatrix() & _trueMask)) &
         bit16(0101010101010101)) != (_trueMask & bit16(0101010101010101)))
      return false;

    return true;
  }

  uint16_t valAt(uint16_t i) const {
    if (i == 8) return _eeVal;

    uint16_t ret = STAR;

    uint8_t eqMask = (_equalityMask & (3 << (i * 2))) >> (i * 2);
    if (eqMask) {
      uint8_t v = (_equalityValues & (3 << (i * 2))) >> (i * 2);
      if (v <= D2) ret = v;
    }

    uint8_t trueMask = (_trueMask & (3 << (i * 2))) >> (i * 2);
    if (trueMask) ret = T;

    return ret;
  }

  int16_t minInteriorDim() const {
    return std::min(minLeftInteriorDim(), minRightInteriorDim());
  }

  int16_t minLeftInteriorDim() const {
    if (_dimLeft != DIM_ANY) return _dimLeft;

    uint16_t ret = 0;
    if (valAt(0) <= D2) ret = std::max(ret, valAt(0));
    if (valAt(1) <= D2) ret = std::max(ret, valAt(1));
    if (valAt(2) <= D2) ret = std::max(ret, valAt(2));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t minRightInteriorDim() const {
    if (_dimRight != DIM_ANY) return _dimRight;

    uint16_t ret = 0;
    if (valAt(0) <= D2) ret = std::max(ret, valAt(0));
    if (valAt(3) <= D2) ret = std::max(ret, valAt(3));
    if (valAt(6) <= D2) ret = std::max(ret, valAt(6));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t maxInteriorDim() const {
    return std::max(maxLeftInteriorDim(), maxRightInteriorDim());
  }

  int16_t maxLeftInteriorDim() const {
    if (_dimLeft != DIM_ANY) return _dimLeft;

    uint16_t ret = 0;
    ret = std::max(ret, valAt(0));
    ret = std::max(ret, valAt(1));
    ret = std::max(ret, valAt(2));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t maxRightInteriorDim() const {
    if (_dimRight != DIM_ANY) return _dimRight;

    uint16_t ret = 0;
    ret = std::max(ret, valAt(0));
    ret = std::max(ret, valAt(3));
    ret = std::max(ret, valAt(6));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t minBoundaryDim() const {
    return std::min(minLeftBoundaryDim(), minRightBoundaryDim());
  }

  int16_t minLeftBoundaryDim() const {
    uint16_t ret = 0;
    if (valAt(3) <= D2) ret = std::max(ret, valAt(3));
    if (valAt(4) <= D2) ret = std::max(ret, valAt(4));
    if (valAt(5) <= D2) ret = std::max(ret, valAt(5));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t minRightBoundaryDim() const {
    uint16_t ret = 0;
    if (valAt(1) <= D2) ret = std::max(ret, valAt(1));
    if (valAt(4) <= D2) ret = std::max(ret, valAt(4));
    if (valAt(7) <= D2) ret = std::max(ret, valAt(7));

    return static_cast<int16_t>(ret) - 1;
  }

  int16_t maxExteriorDim() const {
    uint16_t ret = 3;
    if (valAt(8) <= D2) ret = std::min(ret, valAt(8));
    return static_cast<int16_t>(ret) - 1;
  }

  std::string toString() const {
    std::string ret = "*********";

    for (size_t i = 0; i < 9; i++) {
      if (valAt(i) == F) ret[i] = 'F';
      if (valAt(i) == D0) ret[i] = '0';
      if (valAt(i) == D1) ret[i] = '1';
      if (valAt(i) == D2) ret[i] = '2';
      if (valAt(i) == T) ret[i] = 'T';
    }

    if (_dimLeft != DIM_ANY || _dimRight != DIM_ANY) {
      ret += "@**";
      if (_dimLeft != DIM_ANY) ret[10] = '0' + _dimLeft;
      if (_dimRight != DIM_ANY) ret[11] = '0' + _dimRight;
    }

    return ret;
  }

  CONSTEXPR bool operator==(const DE9IMFilter& other) const {
    return _equalityMask == other._equalityMask &&
           _trueMask == other._trueMask &&
           _equalityValues == other._equalityValues && _eeVal == other._eeVal &&
           _dimLeft == other._dimLeft && _dimRight == other._dimRight;
  }

  bool operator!=(const DE9IMFilter& other) const {
    return !(operator==(other));
  }

 private:
  enum : uint8_t { DIM_ANY = 3 };

  uint16_t _equalityMask = 0;
  uint16_t _trueMask = 0;
  uint16_t _equalityValues = 0;
  uint8_t _eeVal = STAR;
  uint8_t _dimLeft : 2;
  uint8_t _dimRight : 2;
};

class DE9IMMultiFilter {
 public:
  CONSTEXPR DE9IMMultiFilter() {}

  CONSTEXPR DE9IMMultiFilter(const DE9IMFilter& filter) { add(filter); }

  CONSTEXPR DE9IMMultiFilter(std::initializer_list<DE9IMFilter> filters) {
    for (const auto& filter : filters) add(filter);
  }

  DE9IMMultiFilter(const std::vector<DE9IMFilter>& filters) {
    for (const auto& filter : filters) add(filter);
  }

  CONSTEXPR explicit DE9IMMultiFilter(const char* m) {
    if (!m) return;

    size_t start = 0;
    for (size_t i = 0;; i++) {
      if (m[i] && m[i] != '|') continue;
      if (i > start) add(DE9IMFilter(m + start, i - start));
      if (!m[i]) return;
      start = i + 1;
    }
  }

  explicit DE9IMMultiFilter(const std::string& m)
      : DE9IMMultiFilter(m.c_str()) {}

  DE9IMMultiFilter& operator=(const std::string& m) {
    return *this = DE9IMMultiFilter(m);
  }

  DE9IMMultiFilter& operator=(std::initializer_list<DE9IMFilter> filters) {
    return *this = DE9IMMultiFilter(filters);
  }

  bool matches(const DE9IMatrix& a) const {
    for (size_t i = 0; i < _size; i++) {
      if (_filters[i].matches(a)) return true;
    }
    return false;
  }

  int16_t minInteriorDim() const {
    return minOver(&DE9IMFilter::minInteriorDim);
  }

  int16_t minLeftInteriorDim() const {
    return minOver(&DE9IMFilter::minLeftInteriorDim);
  }

  int16_t minRightInteriorDim() const {
    return minOver(&DE9IMFilter::minRightInteriorDim);
  }

  int16_t maxInteriorDim() const {
    return maxOver(&DE9IMFilter::maxInteriorDim);
  }

  int16_t maxLeftInteriorDim() const {
    return maxOver(&DE9IMFilter::maxLeftInteriorDim);
  }

  int16_t maxRightInteriorDim() const {
    return maxOver(&DE9IMFilter::maxRightInteriorDim);
  }

  int16_t minBoundaryDim() const {
    return minOver(&DE9IMFilter::minBoundaryDim);
  }

  int16_t minLeftBoundaryDim() const {
    return minOver(&DE9IMFilter::minLeftBoundaryDim);
  }

  int16_t minRightBoundaryDim() const {
    return minOver(&DE9IMFilter::minRightBoundaryDim);
  }

  int16_t maxExteriorDim() const {
    return maxOver(&DE9IMFilter::maxExteriorDim);
  }

  std::string toString() const {
    std::string ret;
    for (size_t i = 0; i < _size; i++) {
      if (i) ret += "|";
      ret += _filters[i].toString();
    }
    return ret;
  }

  CONSTEXPR bool operator==(const DE9IMFilter& other) const {
    return _size == 1 && _filters[0] == other;
  }

  CONSTEXPR bool operator==(const DE9IMMultiFilter& other) const {
    if (_size != other._size) return false;
    for (size_t i = 0; i < _size; i++) {
      if (!(_filters[i] == other._filters[i])) return false;
    }
    return true;
  }

  CONSTEXPR bool operator!=(const DE9IMMultiFilter& other) const {
    return !(*this == other);
  }

 private:
  static const size_t MAX_FILTERS = 7;

  int16_t minOver(int16_t (DE9IMFilter::*f)() const) const {
    int16_t ret = 3;
    for (size_t i = 0; i < _size; i++) {
      ret = std::min(ret, (_filters[i].*f)());
    }
    return ret;
  }

  int16_t maxOver(int16_t (DE9IMFilter::*f)() const) const {
    int16_t ret = -1;
    for (size_t i = 0; i < _size; i++) {
      ret = std::max(ret, (_filters[i].*f)());
    }
    return ret;
  }

  CONSTEXPR void add(const DE9IMFilter& filter) {
    // dont store the same consecutive filter twice
    if (_size > 0 && _filters[_size - 1] == filter) return;
    if (_size == MAX_FILTERS) {
      throw std::invalid_argument("Too many filters for DE9IMMultiFilter");
    }
    _filters[_size++] = filter;
  }

  DE9IMFilter _filters[MAX_FILTERS];
  uint8_t _size = 0;
};

// often used filters, these are copied verbatim using our multi filter
// with @<maxdimleft><maxdimright> syntax from
// https://en.wikipedia.org/wiki/DE-9IM#Spatial_predicates
static CONSTEXPR DE9IMFilter FANY("*********");
static CONSTEXPR DE9IMFilter FEQUALS("T*F**FFF*");
static CONSTEXPR DE9IMFilter FDISJOINT("FF*FF****");
static CONSTEXPR DE9IMMultiFilter FTOUCHES(
    "FT*******|F**T*****|F***T****");
static CONSTEXPR DE9IMFilter FCONTAINS("T*****FF*");
static CONSTEXPR DE9IMMultiFilter FCOVERS(
    "T*****FF*|*T****FF*|***T**FF*|****T*FF*");
static CONSTEXPR DE9IMMultiFilter FINTERSECTS(
    "T********|*T*******|***T*****|****T****");
static CONSTEXPR DE9IMFilter FWITHIN("T*F**F***");
static CONSTEXPR DE9IMMultiFilter FCOVEREDBY(
    "T*F**F***|*TF**F***|**FT*F***|**F*TF***");
static CONSTEXPR DE9IMMultiFilter FCROSSES(
    "T*T******@01|T*T******@02|T*T******@12|T*****T**@10|T*****T**@20|"
    "T*****T**@21|0********@11");
static CONSTEXPR DE9IMMultiFilter FOVERLAPS(
    "T*T***T**@00|T*T***T**@22|1*T***T**@11");

// often used matrices
static CONSTEXPR DE9IMatrix M0FFFFF102("0FFFFF102");
static CONSTEXPR DE9IMatrix MF0FFFF102("F0FFFF102");
static CONSTEXPR DE9IMatrix MFF0FFF102("FF0FFF102");
static CONSTEXPR DE9IMatrix M0F1FF0FF2("0F1FF0FF2");
static CONSTEXPR DE9IMatrix MFF10F0FF2("FF10F0FF2");
static CONSTEXPR DE9IMatrix MFF1FF00F2("FF1FF00F2");
static CONSTEXPR DE9IMatrix M0FFFFF212("0FFFFF212");
static CONSTEXPR DE9IMatrix MF0FFFF212("F0FFFF212");
static CONSTEXPR DE9IMatrix MFF0FFF212("FF0FFF212");
static CONSTEXPR DE9IMatrix M0F2FF1FF2("0F2FF1FF2");
static CONSTEXPR DE9IMatrix MFF20F1FF2("FF20F1FF2");
static CONSTEXPR DE9IMatrix MFF2FF10F2("FF2FF10F2");
static CONSTEXPR DE9IMatrix MFF1FF0102("FF1FF0102");
static CONSTEXPR DE9IMatrix MFF2FF1212("FF2FF1212");
static CONSTEXPR DE9IMatrix M0FFFFFFF2("0FFFFFFF2");
static CONSTEXPR DE9IMatrix MFF0FFF0F2("FF0FFF0F2");
static CONSTEXPR DE9IMatrix M2FFF1FFF2("2FFF1FFF2");
static CONSTEXPR DE9IMatrix M2FF1FF212("2FF1FF212");
static CONSTEXPR DE9IMatrix M1FF0FF212("1FF0FF212");
static CONSTEXPR DE9IMatrix M10FF0FFF2("10FF0FFF2");
static CONSTEXPR DE9IMatrix M1FFF0FFF2("1FFF0FFF2");
static CONSTEXPR DE9IMatrix MFF1FF0212("FF1FF0212");

static CONSTEXPR DE9IMatrix M2F2FFF2F2("2F2FFF2F2");
static CONSTEXPR DE9IMatrix M1F1FFFFF2("1F1FFFFF2");
static CONSTEXPR DE9IMatrix M1F1FFF2F2("1F1FFF2F2");

static CONSTEXPR DE9IMatrix MFF0FFFFF2("FF0FFFFF2");
static CONSTEXPR DE9IMatrix MFFFFFF0F2("FFFFFF0F2");
static CONSTEXPR DE9IMatrix MFF1FF0FF2("FF1FF0FF2");
static CONSTEXPR DE9IMatrix MFFFFFF102("FFFFFF102");
static CONSTEXPR DE9IMatrix MFF2FF1FF2("FF2FF1FF2");
static CONSTEXPR DE9IMatrix MFFFFFF212("FFFFFF212");
static CONSTEXPR DE9IMatrix MFFFFFFFF2("FFFFFFFF2");

inline bool operator&(const DE9IMFilter a, const DE9IMatrix b) {
  return a.matches(b);
}

inline bool operator&(const DE9IMatrix a, const DE9IMFilter b) {
  return b.matches(a);
}

inline bool operator&(const DE9IMMultiFilter& a, const DE9IMatrix& b) {
  return a.matches(b);
}

inline bool operator&(const DE9IMatrix& a, const DE9IMMultiFilter& b) {
  return b.matches(a);
}

inline bool operator==(const DE9IMFilter& a, const DE9IMMultiFilter& b) {
  return b == a;
}

inline bool operator!=(const DE9IMFilter& a, const DE9IMMultiFilter& b) {
  return !(b == a);
}

inline std::ostream& operator<<(std::ostream& os, const DE9IMatrix a) {
  os << a.toString();
  return os;
}

inline bool operator==(const DE9IMatrix a, const DE9IMatrix b) {
  return a.getMatrix() == b.getMatrix();
}

inline bool operator!=(const std::string& a, const DE9IMatrix b) {
  return a != b.toString();
}

inline bool operator!=(const DE9IMatrix a, const std::string& b) {
  return b != a;
}

inline bool operator!=(const DE9IMatrix a, const DE9IMatrix b) {
  return a.getMatrix() != b.getMatrix();
}

}  // namespace geo
}  // namespace util

#endif  // UTIL_GEO_DE9IMATRIX_H_
