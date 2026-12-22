// Copyright 2026, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Author: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#ifndef UTIL_GEO_XSORTEDCOLLECTION_H_
#define UTIL_GEO_XSORTEDCOLLECTION_H_

#include "util/geo/Line.h"
#include "util/geo/Point.h"
#include "util/geo/Polygon.h"
#include "util/geo/Box.h"
#include "util/geo/IntervalIdx.h"

namespace util {
namespace geo {

enum GeomType : uint8_t {
  SWEEP_POINT = 1,
  SWEEP_LINESTRING = 2,
  SWEEP_POLYGON = 3,
};

template <typename T>
struct BoxVal {
  T x;
  size_t id;
  T loY;
  T upY;
  bool out;
  double areaOrLen;
  GeomType type;
};

template <typename T>
class XSortedCollection {
 public:
  XSortedCollection(){};
  XSortedCollection(const MultiPolygon<T>& mp);
  XSortedCollection(const MultiLine<T>& mp);
  XSortedCollection(const MultiPoint<T>& mp);
  XSortedCollection(const Polygon<T>& mp);
  XSortedCollection(const Line<T>& mp);
  XSortedCollection(const Point<T>& mp);
  XSortedCollection(const XSortedPolygon<T>& xp);
  XSortedCollection(const XSortedLine<T>& xl);
  XSortedCollection(const Collection<T>& c);

  const std::vector<BoxVal<T>>& sweepEvents() const { return _sweepEvents; }
  const XSortedPolygon<T>& getPolygon(size_t i) const { return _polygons[i]; }
  const XSortedLine<T>& getLine(size_t i) const { return _lines[i]; }
  const Point<T>& getPoint(size_t i) const { return _points[i]; }

  Box<T> boundingBox(GeomType type, size_t i) const {
    switch (type) {
      case SWEEP_POINT:
        return util::geo::Box<T>(getPoint(i), getPoint(i));
      case SWEEP_LINESTRING:
        return getLine(i).boundingBox();
      case SWEEP_POLYGON:
        return getPolygon(i).boundingBox();
    }

    return {};
  }

  const util::geo::Box<T>& boundingBox() const { return _bbox; }

  size_t size() const {
    return _polygons.size() + _lines.size() + _points.size();
  }

  bool empty() const { return size() == 0; }

  // whether any two geometries of this collection intersect (or touch)
  bool selfIntersects() const;

 private:
  std::vector<XSortedPolygon<T>> _polygons;
  std::vector<XSortedLine<T>> _lines;
  std::vector<Point<T>> _points;
  std::vector<BoxVal<T>> _sweepEvents;

  util::geo::Box<T> _bbox;

  void add(const MultiPolygon<T>& mp);
  void add(const XSortedPolygon<T>& mp);

  void add(const MultiLine<T>& ml);
  void add(const XSortedLine<T>& l);
  // `Line<T>` derives from `std::vector<Point<T>>`, so without this overload it
  // would bind to `add(const MultiPoint<T>&)` and lose its segments.
  void add(const Line<T>& l) { add(XSortedLine<T>(l)); }

  void add(const MultiPoint<T>& mp);
  void add(const Point<T>& mp);

  void add(const Collection<T>& c);

  void finalize();

  bool intersects(GeomType ta, size_t a, GeomType tb, size_t b) const;
};

template <typename T>
inline bool operator<(const BoxVal<T>& boxa, const BoxVal<T>& boxb) {
  if (boxa.x < boxb.x) return true;
  if (boxa.x > boxb.x) return false;

  if (!boxa.out && boxb.out) return true;
  if (boxa.out && !boxb.out) return false;

  // everything before a polygon
  if (boxa.type != SWEEP_POLYGON && (boxb.type == SWEEP_POLYGON)) return true;
  if ((boxa.type == SWEEP_POLYGON) && boxb.type != SWEEP_POLYGON) return false;

  // points before lines
  if ((boxa.type == SWEEP_POINT) && (boxb.type == SWEEP_LINESTRING))
    return true;
  if ((boxb.type == SWEEP_POINT) && (boxa.type == SWEEP_LINESTRING))
    return false;

  // smaller polygons before larger
  if ((boxa.type == SWEEP_POLYGON) && (boxb.type == SWEEP_POLYGON) &&
      boxa.areaOrLen < boxb.areaOrLen)
    return true;
  if ((boxa.type == SWEEP_POLYGON) && (boxb.type == SWEEP_POLYGON) &&
      boxa.areaOrLen > boxb.areaOrLen)
    return false;

  // shorter lines before longer
  if ((boxa.type == SWEEP_LINESTRING) && (boxb.type == SWEEP_LINESTRING) &&
      boxa.areaOrLen < boxb.areaOrLen)
    return true;
  if ((boxa.type == SWEEP_LINESTRING) && (boxb.type == SWEEP_LINESTRING) &&
      boxa.areaOrLen > boxb.areaOrLen)
    return false;

  return false;
}

template <typename T>
inline bool operator>(const BoxVal<T>& boxa, const BoxVal<T>& boxb) {
  return boxb < boxa;
}

template <typename T>
inline bool operator==(const BoxVal<T>& boxa, const BoxVal<T>& boxb) {
  return !(boxb < boxa) && !(boxa < boxb);
}

#include "util/geo/XSortedCollection.tpp"
}  // namespace geo
}  // namespace util

#endif  // UTIL_GEO_XSORTEDCOLLECTION_H_
