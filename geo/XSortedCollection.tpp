// Copyright 2025, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Authors: Patrick Brosi <brosi@informatik.uni-freiburg.de>

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const MultiPolygon<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const MultiLine<T>& ml) {
  add(ml);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const MultiPoint<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const Polygon<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const Line<T>& ml) {
  add(ml);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const Point<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const XSortedPolygon<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const XSortedLine<T>& mp) {
  add(mp);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
XSortedCollection<T>::XSortedCollection(const Collection<T>& c) {
  add(c);

  finalize();
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const Collection<T>& c) {
  for (const auto& a : c) {
    if (a.getType() == 0) add(a.getPoint());
    if (a.getType() == 1) add(a.getLine());
    if (a.getType() == 2) add(a.getPolygon());
    if (a.getType() == 3) {
      for (const auto& l : a.getMultiLine()) add(l);
    }
    if (a.getType() == 4) {
      for (const auto& p : a.getMultiPolygon()) add(p);
    }
    if (a.getType() == 5) {
      add(a.getCollection());
    }
    if (a.getType() == 6) {
      for (const auto& p : a.getMultiPoint()) add(p);
    }
  }
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const MultiPolygon<T>& mp) {
  _polygons.reserve(mp.size());
  for (const auto& p : mp) add(p);
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const MultiLine<T>& ml) {
  _lines.reserve(ml.size());
  for (const auto& l : ml) add(l);
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const MultiPoint<T>& mp) {
  _points.reserve(mp.size());
  for (const auto& p : mp) add(p);
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const Point<T>& p) {
  if (p.empty()) return;
  _points.push_back(p);
  _bbox = util::geo::extendBox(p, _bbox);
  _sweepEvents.push_back({p.getX(), _points.size() - 1, p.getY(), p.getY(),
                          false, 0, SWEEP_POINT});
  _sweepEvents.push_back(
      {p.getX(), _points.size() - 1, p.getY(), p.getY(), true, 0, SWEEP_POINT});
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const XSortedLine<T>& l) {
  if (l.size() == 0) return;
  _lines.push_back(l);
  _bbox = util::geo::extendBox(_lines.back().boundingBox(), _bbox);
  _sweepEvents.push_back({_lines.back().boundingBox().getLowerLeft().getX(),
                          _lines.size() - 1,
                          _lines.back().boundingBox().getLowerLeft().getY(),
                          _lines.back().boundingBox().getUpperRight().getY(),
                          false, _lines.back().length(), SWEEP_LINESTRING});
  _sweepEvents.push_back({_lines.back().boundingBox().getUpperRight().getX(),
                          _lines.size() - 1,
                          _lines.back().boundingBox().getLowerLeft().getY(),
                          _lines.back().boundingBox().getUpperRight().getY(),
                          true, _lines.back().length(), SWEEP_LINESTRING});
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::add(const XSortedPolygon<T>& p) {
  if (p.empty()) return;
  _polygons.push_back(p);
  _bbox = util::geo::extendBox(_polygons.back().boundingBox(), _bbox);
  _sweepEvents.push_back({_polygons.back().boundingBox().getLowerLeft().getX(),
                          _polygons.size() - 1,
                          _polygons.back().boundingBox().getLowerLeft().getY(),
                          _polygons.back().boundingBox().getUpperRight().getY(),
                          false, _polygons.back().area(), SWEEP_POLYGON});
  _sweepEvents.push_back({_polygons.back().boundingBox().getUpperRight().getX(),
                          _polygons.size() - 1,
                          _polygons.back().boundingBox().getLowerLeft().getY(),
                          _polygons.back().boundingBox().getUpperRight().getY(),
                          true, _polygons.back().area(), SWEEP_POLYGON});
}

// _____________________________________________________________________________
template <typename T>
void XSortedCollection<T>::finalize() {
  std::sort(_sweepEvents.begin(), _sweepEvents.end());
}

// _____________________________________________________________________________
template <typename T>
bool XSortedCollection<T>::selfIntersects() const {
  // careful: this selfIntersects() only checks if any member pair (a, b) exists
  // where a intersects b. It does NOT check whether we have a self-intersecting
  // member
  IntervalIdx<T, std::pair<GeomType, size_t>> actives;

  for (const auto& e : _sweepEvents) {
    if (e.out) {
      actives.erase({e.loY, e.upY}, {e.type, e.id});
      continue;
    }

    if (actives.overlap_find_all(
            {e.loY, e.upY},
            [&](const IntervalVal<T, std::pair<GeomType, size_t>>& o) {
              return intersects(e.type, e.id, o.v.first, o.v.second);
            }))
      return true;

    actives.insert({e.loY, e.upY}, {e.type, e.id});
  }

  return false;
}

// _____________________________________________________________________________
template <typename T>
bool XSortedCollection<T>::intersects(GeomType ta, size_t a, GeomType tb,
                                      size_t b) const {
  if (ta > tb) return intersects(tb, b, ta, a);

  if (ta == SWEEP_POINT && tb == SWEEP_POINT)
    return DE9IM(getPoint(a), getPoint(b)).intersects();
  if (ta == SWEEP_POINT && tb == SWEEP_LINESTRING)
    return DE9IM(getPoint(a), getLine(b)).intersects();
  if (ta == SWEEP_POINT) return DE9IM(getPoint(a), getPolygon(b)).intersects();
  if (tb == SWEEP_LINESTRING) return DE9IM(getLine(a), getLine(b)).intersects();
  if (ta == SWEEP_LINESTRING)
    return DE9IM(getLine(a), getPolygon(b)).intersects();
  return DE9IM(getPolygon(a), getPolygon(b)).intersects();
}
