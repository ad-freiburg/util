// Copyright 2016, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Author: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#ifndef UTIL_GEO_LINE_H_
#define UTIL_GEO_LINE_H_

#include <math.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <set>
#include <type_traits>
#include <vector>

#include "./Box.h"
#include "./Point.h"
#include "util/Misc.h"

namespace util {
namespace geo {

template <typename T>
class Line : public std::vector<Point<T>> {
  using std::vector<Point<T>>::vector;
};

template <typename T>
using LineSegment = std::pair<Point<T>, Point<T>>;

template <typename T>
struct AngledLineSegment {
  LineSegment<T> seg;
  int16_t prevAng;
  bool firstIsBoundary;
  int16_t nextAng;
  bool secondIsBoundary;
};

template <typename T>
bool intersects(const LineSegment<T>& ls1, const LineSegment<T>& ls2);
template <typename T>
bool contains(const Point<T>& p, const LineSegment<T>& ls);
template <typename T>
bool overlaps(const LineSegment<T>& a, const LineSegment<T>& b);

template <typename T>
inline bool selfIntersects(const LineSegment<T>& a, const LineSegment<T>& b) {
  if (a.first == b.first && a.second == b.second) return false;
  if (a.second == b.first) return contains(b.second, a) || contains(a.first, b);
  if (b.second == a.first) return contains(a.second, b) || contains(b.first, a);
  return intersects(a, b);
}

// _____________________________________________________________________________
template <typename T>
inline bool sameOrig(const LineSegment<T>& a, const LineSegment<T>& b) {
  if (a.first.getX() <= a.second.getX() && b.first.getX() <= b.second.getX())
    return a.first == b.first;
  if (a.first.getX() <= a.second.getX() && b.first.getX() >= b.second.getX())
    return a.first == b.second;
  if (a.first.getX() >= a.second.getX() && b.first.getX() <= b.second.getX())
    return a.second == b.first;
  if (a.first.getX() >= a.second.getX() && b.first.getX() >= b.second.getX())
    return a.second == b.second;

  return false;
}

// _____________________________________________________________________________
inline double angBetween(double p1x, double p1y, double q1x, double q1y) {
  double dY = q1y - p1y;
  double dX = q1x - p1x;
  return atan2(dY, dX);
}

// _____________________________________________________________________________
template <typename T>
inline double angBetween(const Point<T>& p1, const Point<T>& q1) {
  return angBetween(p1.getX(), p1.getY(), q1.getX(), q1.getY());
}

// _____________________________________________________________________________
template <typename T>
inline double angBetween(const Point<T>& o, const Point<T>& p1,
                         const Point<T>& p2) {
  double dy1 = p1.getY() - o.getY();
  double dy2 = p2.getY() - o.getY();
  double dx1 = p1.getX() - o.getX();
  double dx2 = p2.getX() - o.getX();

  return atan2(dy1 * dx2 - dy2 * dx1, dx1 * dx2 + dy1 * dy2);
}

template <typename T>
struct XSortedTuple {
  // a tuple used in X-sorted linestrings and polygons.
  // we do not store the corresponding line segment explicitly, but only the
  // other point, with "vals" holding which of the two points comes first on
  // bit 1, and whether this element is an out event on bit 0. Bit 2 is 1 if
  // the line is completely empty.
  // bit 3 holds whether the line segment was reversed due to the x order
  // bit 4 holds whether the first segment point was part of the boundary
  // bit 5 holds whether the second segment point was part of the boundary
  // for 64bit points, we thus safe 16 bytes (~29%), which let's more
  // XSortedTuples fit into the CPU caches during tests for intersect / contains
  // (in particular the binary search during startup), and also makes for faster
  // reading from disk
  Point<T> p;
  Point<T> other;
  int16_t outAngle = 0;
  int16_t inAngle = 0;
  uint8_t vals = 0;

  // explicit padding, so that XSortedTuple<int32_t> contains no compiler
  // padding
  uint8_t _pad[3] = {0, 0, 0};

  XSortedTuple() {}
  XSortedTuple(const Point<T>& p, bool out) : p(p), vals(0) {
    if (out) vals = 1;
    vals += 4;
  }
  XSortedTuple(const Point<T>& p, const LineSegment<T>& seg, bool rev,
               double prevAngle, double nextAngle, bool out)
      : XSortedTuple(p, seg, rev, prevAngle, nextAngle, false, false, out) {}
  XSortedTuple(const Point<T>& p, const LineSegment<T>& seg, bool rev,
               double prevAngle, double nextAngle, bool firstIsBoundary,
               bool secondIsBoundary, bool out)
      : p(p), vals(0) {
    if (out) vals = 1;
    if (rev) vals += 8;
    if (seg.first == p) {
      vals += 2;
      other = seg.second;
    } else if (seg.second == p) {
      other = seg.first;
    }

    outAngle = nextAngle > M_PI ? 32767 : (nextAngle / M_PI) * 32766;
    inAngle = prevAngle > M_PI ? 32767 : (prevAngle / M_PI) * 32766;

    if (firstIsBoundary) vals += 16;
    if (secondIsBoundary) vals += 32;
  }

  double nextAng() const { return ((1.0 * outAngle) / 32766.0) * M_PI; }
  double prevAng() const { return ((1.0 * inAngle) / 32766.0) * M_PI; }

  int16_t rawNextAng() const { return outAngle; }
  int16_t rawPrevAng() const { return inAngle; }

  bool firstIsBoundary() const { return vals & 16; }
  bool secondIsBoundary() const { return vals & 32; }

  LineSegment<T> seg() const {
    if (vals & 4) return {{0, 0}, {0, 0}};
    if (vals & 2) return {p, other};
    return {other, p};
  }

  LineSegment<T> origSeg() const {
    if (vals & 4) {
      return {{0, 0}, {0, 0}};
    }
    if (vals & 2) {
      if (vals & 8) return {other, p};
      return {p, other};
    }

    if (vals & 8) return {p, other};
    return {other, p};
  }

  AngledLineSegment<T> origSegAng() const {
    if (vals & 4) {
      return {{{0, 0}, {0, 0}},
              rawPrevAng(),
              firstIsBoundary(),
              rawNextAng(),
              secondIsBoundary()};
    }
    if (vals & 2) {
      if (vals & 8)
        return {{other, p},
                rawPrevAng(),
                firstIsBoundary(),
                rawNextAng(),
                secondIsBoundary()};
      return {{p, other},
              rawPrevAng(),
              firstIsBoundary(),
              rawNextAng(),
              secondIsBoundary()};
    }

    if (vals & 8)
      return {{p, other},
              rawPrevAng(),
              firstIsBoundary(),
              rawNextAng(),
              secondIsBoundary()};
    return {{other, p},
            rawPrevAng(),
            firstIsBoundary(),
            rawNextAng(),
            secondIsBoundary()};
  }

  bool out() const { return vals & 1; }

  bool isMyIn(const XSortedTuple<T>& in) const {
    return out() && !in.out() && in.p == other && in.other == p &&
           in.outAngle == outAngle && in.inAngle == inAngle &&
           (in.vals ^ 3) == vals;
  }
};

#define UTIL_GEO_XSORTEDTUPLE_NO_PADDING(T)                   \
  static_assert(sizeof(XSortedTuple<T>) == 4 * sizeof(T) + 8, \
                "XSortedTuple<" #T "> must not contain padding!");
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(int8_t)
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(int16_t)
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(int32_t)
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(int64_t)
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(float)
UTIL_GEO_XSORTEDTUPLE_NO_PADDING(double)
#undef UTIL_GEO_XSORTEDTUPLE_NO_PADDING

#if __cplusplus >= 201703L
// for integer types: no padding bits at all
#define UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR(T)                          \
  static_assert(                                                      \
      std::has_unique_object_representations<XSortedTuple<T>>::value, \
      "XSortedTuple<" #T "> must not contain padding");
UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR(int8_t)
UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR(int16_t)
UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR(int32_t)
UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR(int64_t)
#undef UTIL_GEO_XSORTEDTUPLE_UNIQUE_REPR
#endif

template <typename T>
bool operator==(const XSortedTuple<T>& a, const XSortedTuple<T>& b) {
  return a.p == b.p && a.other == b.other && a.outAngle == b.outAngle &&
         a.inAngle == b.inAngle && a.vals == b.vals;
}

template <typename T>
bool operator!=(const XSortedTuple<T>& a, const XSortedTuple<T>& b) {
  return !(a == b);
}

template <typename T>
bool operator<(const XSortedTuple<T>& a, const XSortedTuple<T>& b) {
  if (a.p.getX() < b.p.getX()) return true;
  if (a.p.getX() == b.p.getX()) return {!a.out() && b.out()};

  return false;
}

template <typename T>
bool operator<(const LineSegment<T>& a, const LineSegment<T>& b) {
  auto af = a.first;
  auto as = a.second;

  auto bf = b.first;
  auto bs = b.second;

  if (as.getX() < af.getX()) std::swap(af, as);
  if (bs.getX() < bf.getX()) std::swap(bf, bs);

  // this should be implicitely catched by the comparisons below,
  // however, because of floating point imprecisions, we might decide
  // < for equivalent segments. This is a problem, as segments are only
  // identified via they coordinates, not by some ID, in the active sets
  if (af.getX() == bf.getX() && af.getY() == bf.getY() &&
      as.getX() == bs.getX() && as.getY() == bs.getY()) {
    return false;
  }

  // special case: we touch a the end / beginning, always classify the same to
  // avoid transitivity problems for this operator
  if (as == bf && as.getX() != af.getX() && bs.getX() != bf.getX())
    return false;
  if (bs == af && as.getX() != af.getX() && bs.getX() != bf.getX()) return true;

  if (af.getX() < bf.getX() || bf.getX() == bs.getX()) {
    // a was first in active set
    if (af.getX() != as.getX()) {
      // check whether first point of b is right of or left of a
      double d =
          -((1.0 * bf.getX() - af.getX()) * (1.0 * as.getY() - af.getY()) -
            (1.0 * bf.getY() - af.getY()) * (1.0 * as.getX() - af.getX()));
      if (d < 0) return false;
      if (d > 0) return true;

      // if we arrive here, first point of b was EXACTLY on a, we have to decide
      // based on the second point of b
      d = -((1.0 * bs.getX() - af.getX()) * (1.0 * as.getY() - af.getY()) -
            (1.0 * bs.getY() - af.getY()) * (1.0 * as.getX() - af.getX()));
      if (d < 0) return false;
      if (d > 0) return true;
    }
  } else {
    // b was first in active set
    if (bf.getX() != bs.getX()) {
      // check whether first point of a is right of or left of b
      double d =
          ((1.0 * af.getX() - bf.getX()) * (1.0 * bs.getY() - bf.getY()) -
           (1.0 * af.getY() - bf.getY()) * (1.0 * bs.getX() - bf.getX()));
      if (d < 0) return false;
      if (d > 0) return true;

      // if we arrive here, first point of a was EXACTLY on b, we have to decide
      // based on the second point of a
      d = ((1.0 * as.getX() - bf.getX()) * (1.0 * bs.getY() - bf.getY()) -
           (1.0 * as.getY() - bf.getY()) * (1.0 * bs.getX() - bf.getX()));
      if (d < 0) return false;
      if (d > 0) return true;
    }
  }

  // a and b are colinear
  return af.getY() < bf.getY() ||
         (af.getY() == bf.getY() && af.getX() < bf.getX()) ||
         (af.getY() == bf.getY() && af.getX() == bf.getX() &&
          as.getY() < bs.getY()) ||
         (af.getY() == bf.getY() && af.getX() == bf.getX() &&
          as.getY() == bs.getY() && as.getX() < bs.getX());
}

template <typename T>
bool operator>(const LineSegment<T>& a, const LineSegment<T>& b) {
  return b < a;
}

template <typename T>
bool operator<(const AngledLineSegment<T>& a, const AngledLineSegment<T>& b) {
  return a.seg < b.seg;
}

template <typename T>
bool operator>(const AngledLineSegment<T>& a, const AngledLineSegment<T>& b) {
  return b.seg < a.seg;
}

template <typename T>
bool sameLeftX(const LineSegment<T>& a, const LineSegment<T>& b) {
  if (a.first.getX() < a.second.getX()) {
    if (b.first.getX() < b.second.getX()) {
      return a.first.getX() == b.first.getX();
    } else {
      return a.first.getX() == b.second.getX();
    }
  } else {
    if (b.first.getX() < b.second.getX()) {
      return a.second.getX() == b.first.getX();
    } else {
      return a.second.getX() == b.second.getX();
    }
  }
}

template <typename T>
bool selfIntersectsNaive(const std::vector<XSortedTuple<T>>& events) {
  for (size_t i = 0; i < events.size(); i++) {
    if (events[i].out()) continue;
    const auto a = events[i].origSeg();

    for (size_t j = i + 1; j < events.size(); j++) {
      if (events[j].out()) continue;
      const auto b = events[j].origSeg();

      if (!intersects(getBoundingBox(a), getBoundingBox(b))) continue;
      if (selfIntersects(a, b) || overlaps(a, b)) return true;
    }
  }

  return false;
}

template <typename T>
bool selfIntersects(const std::vector<XSortedTuple<T>>& events) {
  if (events.size() <= 2 * 12) return selfIntersectsNaive(events);

  std::set<LineSegment<T>> active;

  size_t i = 0;

  while (i < events.size()) {
    if (!events[i].out()) {
      auto r = active.insert(events[i].origSeg());
      if (!r.second) return true;

      auto a = r.first;
      if (a != active.begin() && selfIntersects(*std::prev(a), *a)) return true;

      auto next = std::next(a);
      if (next != active.end() && selfIntersects(*next, *a)) return true;
    } else {
      auto toDel = active.find(events[i].origSeg());
      if (toDel == active.end()) return true;  // order broken

      auto next = std::next(toDel);
      if (toDel != active.begin() && next != active.end() &&
          selfIntersects(*std::prev(toDel), *next))
        return true;

      active.erase(toDel);
    }

    i++;
  }

  return false;
}

template <typename T>
class XSortedLine {
 public:
  XSortedLine() {}

  XSortedLine(const Line<T>& line) {
    if (line.size() < 2) return;
    _first = line.front();
    _last = line.back();

    const bool open = line.front() != line.back();

    bool haveLastNextAng = false;
    double lastNextAng = 0;
    bool haveLastDir = false;
    double lastDir = 0;
    double cumAng = 0;
    double minAng = 0;
    double maxAng = 0;

    _line.reserve(2 * line.size());
    _bbox = extendBox(line[0], _bbox);
    for (size_t i = 1; i < line.size(); i++) {
      _bbox = extendBox(line[i], _bbox);
      _len += dist(line[i - 1], line[i]);

      if (line[i - 1].getX() == line[i].getX() &&
          line[i - 1].getY() == line[i].getY())
        continue;
      T len = boundedAbsDiff(line[i - 1].getX(), line[i].getX());
      if (len > _maxSegLen) _maxSegLen = len;

      double prevAng = 0;
      double nextAng = 0;

      if (open && i == 1) {
        prevAng = 2 * M_PI;
      } else if (haveLastDir) {
        prevAng = lastDir > 0 ? lastDir - M_PI : lastDir + M_PI;
      } else {
        size_t prev;

        if (i > 1)
          prev = i - 2;
        else
          prev = line.size() - 1;

        while (line[prev].getX() == line[i - 1].getX() &&
               line[prev].getY() == line[i - 1].getY() && prev != i - 1) {
          if (prev > 0)
            prev = prev - 1;
          else
            prev = line.size() - 1;
        }

        prevAng = util::geo::angBetween(line[i - 1], line[prev]);
      }

      // direction of the current segment
      haveLastDir = haveLastNextAng;
      lastDir = lastNextAng;

      if (open && i == line.size() - 1) {
        nextAng = 2 * M_PI;
      } else {
        size_t next = i + 1 < line.size() ? i + 1 : 0;

        while (line[next].getX() == line[i].getX() &&
               line[next].getY() == line[i].getY() && next != i) {
          next = (next + 1) % line.size();
        }

        nextAng = util::geo::angBetween(line[i], line[next]);
        haveLastNextAng = true;
        lastNextAng = nextAng;

        if (open) {
          double dir = haveLastDir
                           ? lastDir
                           : util::geo::angBetween(line[i - 1], line[i]);
          double t = nextAng - dir;
          if (t > M_PI) t -= 2 * M_PI;
          if (t <= -M_PI) t += 2 * M_PI;
          cumAng += t;
          minAng = std::min(minAng, cumAng);
          maxAng = std::max(maxAng, cumAng);
        }
      }

      if (line[i - 1].getX() < line[i].getX()) {
        _line.push_back({line[i - 1],
                         {line[i - 1], line[i]},
                         false,
                         prevAng,
                         nextAng,
                         i == 1,
                         i == line.size() - 1,
                         false});
        _line.push_back({line[i],
                         {line[i - 1], line[i]},
                         false,
                         prevAng,
                         nextAng,
                         i == 1,
                         i == line.size() - 1,
                         true});
      } else {
        _line.push_back({line[i - 1],
                         {line[i], line[i - 1]},
                         true,
                         prevAng,
                         nextAng,
                         i == 1,
                         i == line.size() - 1,
                         true});
        _line.push_back({line[i],
                         {line[i], line[i - 1]},
                         true,
                         prevAng,
                         nextAng,
                         i == 1,
                         i == line.size() - 1,
                         false});
      }
    }

    std::sort(_line.begin(), _line.end());

    double l = _len;
    _len = 0;
    setLength(l);

    if (!_line.empty() && (!open || maxAng - minAng >= M_PI - 0.000001) &&
        util::geo::selfIntersects(_line))
      setFlags(SELF_INTERSECTS);
  }

  XSortedLine(const LineSegment<T>& line) {
    _line.resize(2);
    if (line.first.getX() < line.second.getX()) {
      _line[0] = {line.first, {line.first, line.second},
                  false,      2 * M_PI,
                  2 * M_PI,   true,
                  true,       false};
      _line[1] = {line.second, {line.first, line.second},
                  false,       2 * M_PI,
                  2 * M_PI,    true,
                  true,        true};
    } else {
      _line[0] = {line.second, {line.second, line.first},
                  true,        2 * M_PI,
                  2 * M_PI,    true,
                  true,        false};
      _line[1] = {line.first, {line.second, line.first},
                  true,       2 * M_PI,
                  2 * M_PI,   true,
                  true,       true};
    }
    _maxSegLen = boundedAbsDiff(line.first.getX(), line.second.getX());
    _first = line.first;
    _last = line.second;
    _bbox = getBoundingBox(line);
    setLength(len(line));
  }

  bool operator==(const XSortedLine<T>& other) const {
    return _maxSegLen == other._maxSegLen && _line == other._line &&
           _first == other._first && _last == other._last;
  }

  size_t size() const { return _line.size(); }

  bool empty() const { return _line.size() == 0; }

  T getMaxSegLen() const { return _maxSegLen; }
  void setMaxSegLen(T l) { _maxSegLen = l; }

  Point<T> firstPoint() const { return _first; }
  Point<T> lastPoint() const { return _last; }

  void setFirstPoint(const Point<T>& p) { _first = p; }
  void setLastPoint(const Point<T>& p) { _last = p; }

  const std::vector<XSortedTuple<T>>& rawLine() const { return _line; }
  std::vector<XSortedTuple<T>>& rawLine() { return _line; }

  Box<T> boundingBox() const { return _bbox; }
  void setBoundingBox(const Box<T>& bbox) { _bbox = bbox; }

  double length() const {
    uint64_t b;
    std::memcpy(&b, &_len, sizeof(b));
    b &= ~FLAG_MASK;
    double l;
    std::memcpy(&l, &b, sizeof(l));
    return l;
  }

  void setLength(double len) {
    uint64_t l, b;
    std::memcpy(&l, &len, sizeof(l));
    std::memcpy(&b, &_len, sizeof(b));
    b = (l & ~FLAG_MASK) | (b & FLAG_MASK);
    std::memcpy(&_len, &b, sizeof(b));
  }

  // raw value of _len, including the flag bits
  double rawLengthAndFlags() const { return _len; }
  void setRawLengthAndFlags(double l) { _len = l; }

  bool selfIntersects() const { return flags() & SELF_INTERSECTS; }

  uint8_t flags() const {
    uint64_t b;
    std::memcpy(&b, &_len, sizeof(b));
    return b & FLAG_MASK;
  }

  void setFlags(uint8_t flags) {
    uint64_t b;
    std::memcpy(&b, &_len, sizeof(b));
    b = (b & ~FLAG_MASK) | (flags & FLAG_MASK);
    std::memcpy(&_len, &b, sizeof(b));
  }

  static const uint8_t SELF_INTERSECTS = 2;
  static const uint64_t FLAG_MASK = 3;

 private:
  std::vector<XSortedTuple<T>> _line;
  Point<T> _first;
  Point<T> _last;
  T _maxSegLen = 0;
  Box<T> _bbox;
  double _len = 0;
};

template <typename T>
using MultiLine = std::vector<Line<T>>;

}  // namespace geo
}  // namespace util

#endif  // UTIL_GEO_LINE_H_
