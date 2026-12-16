// Copyright 2016, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Authors: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#include "util/Test.h"
#include "util/log/Log.h"
#include "util/geo/Geo.h"
#include "util/geo/Grid.h"
#include "util/geo/RTree.h"
#include "util/geo/output/GeoJsonOutput.h"
#include "util/tests/GeoTest.h"

using namespace util;
using namespace util::geo;

// _____________________________________________________________________________
static void testDE9IMEmpty() {
  auto point = pointFromWKT<double>("POINT(4.5 4.5)");
  auto line = lineFromWKT<double>("LINESTRING(10 4.5, 12 4.5)");
  auto poly = polygonFromWKT<double>("POLYGON((0 0, 10 0, 10 10, 0 10, 0 0))");
  auto polyWithInner = polygonFromWKT<double>(
      "POLYGON((0 0, 10 0, 10 10, 0 10, 0 0), (4 4, 5 4, 5 5, 4 5, 4 4))");

  auto emptyLine = lineFromWKT<double>("LINESTRING EMPTY");
  auto emptyPoly = polygonFromWKT<double>("POLYGON EMPTY");
  // a polygon with an empty outer ring is empty, even if it has inner rings
  Polygon<double> emptyOuter(
      Ring<double>(),
      {lineFromWKT<double>("LINESTRING(4 4, 5 4, 5 5, 4 5, 4 4)")});

  XSortedLine<double> lineX(line);
  XSortedPolygon<double> polyX(poly);
  XSortedPolygon<double> polyWithInnerX(polyWithInner);

  XSortedLine<double> emptyLineX(emptyLine);
  XSortedPolygon<double> emptyPolyX(emptyPoly);
  XSortedPolygon<double> emptyOuterX(emptyOuter);

  // point / empty
  TEST(geo::DE9IM(point, emptyLineX), ==, "FF0FFFFF2");
  TEST(geo::DE9IM(emptyLineX, point), ==, "FFFFFF0F2");
  TEST(geo::DE9IM(point, emptyPolyX), ==, "FF0FFFFF2");
  TEST(geo::DE9IM(emptyPolyX, point), ==, "FFFFFF0F2");
  TEST(geo::DE9IM(point, emptyOuterX), ==, "FF0FFFFF2");
  TEST(geo::DE9IM(emptyOuterX, point), ==, "FFFFFF0F2");

  // line / empty
  TEST(geo::DE9IM(lineX, emptyLineX), ==, "FF1FF0FF2");
  TEST(geo::DE9IM(emptyLineX, lineX), ==, "FFFFFF102");
  TEST(geo::DE9IM(lineX, emptyPolyX), ==, "FF1FF0FF2");
  TEST(geo::DE9IM(emptyPolyX, lineX), ==, "FFFFFF102");
  TEST(geo::DE9IM(lineX, emptyOuterX), ==, "FF1FF0FF2");
  TEST(geo::DE9IM(emptyOuterX, lineX), ==, "FFFFFF102");

  // polygon / empty
  TEST(geo::DE9IM(polyX, emptyLineX), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyLineX, polyX), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyX, emptyPolyX), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyPolyX, polyX), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyX, emptyOuterX), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyOuterX, polyX), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyWithInnerX, emptyPolyX), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyPolyX, polyWithInnerX), ==, "FFFFFF212");

  // empty / empty
  TEST(geo::DE9IM(emptyLineX, emptyLineX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyLineX, emptyPolyX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPolyX, emptyLineX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPolyX, emptyPolyX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyOuterX, emptyOuterX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyOuterX, emptyPolyX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPolyX, emptyOuterX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyLineX, emptyOuterX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyOuterX, emptyLineX), ==, "FFFFFFFF2");

  // empty point
  auto emptyPoint = pointFromWKT<double>("POINT EMPTY");
  TEST(emptyPoint.empty());

  TEST(geo::DE9IM(emptyPoint, emptyPoint), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPoint, point), ==, "FFFFFF0F2");
  TEST(geo::DE9IM(point, emptyPoint), ==, "FF0FFFFF2");
  TEST(geo::DE9IM(emptyPoint, lineX), ==, "FFFFFF102");
  TEST(geo::DE9IM(lineX, emptyPoint), ==, "FF1FF0FF2");
  TEST(geo::DE9IM(emptyPoint, polyX), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyX, emptyPoint), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyPoint, polyWithInnerX), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyWithInnerX, emptyPoint), ==, "FF2FF1FF2");
  TEST(geo::DE9IM(emptyPoint, emptyLineX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyLineX, emptyPoint), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPoint, emptyPolyX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPolyX, emptyPoint), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPoint, emptyOuterX), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyOuterX, emptyPoint), ==, "FFFFFFFF2");

  TEST(emptyPoint == Point<double>());
  TEST(!geo::DE9IM(emptyPoint, emptyPoint).equals());
  TEST(!geo::DE9IM(emptyPoint, emptyPoint).intersects());
  TEST(geo::DE9IM(emptyPoint, emptyPoint).disjoint());

  // narrower integer coordinates
  Point<int32_t> emptyPointI;
  Point<int32_t> pointI(4, 4);
  XSortedLine<int32_t> lineXI(Line<int32_t>{{10, 4}, {12, 4}});
  XSortedPolygon<int32_t> polyXI(Polygon<int32_t>(
      Line<int32_t>{{0, 0}, {10, 0}, {10, 10}, {0, 10}, {0, 0}}));
  TEST(geo::DE9IM(emptyPointI, emptyPointI), ==, "FFFFFFFF2");
  TEST(geo::DE9IM(emptyPointI, pointI), ==, "FFFFFF0F2");
  TEST(geo::DE9IM(pointI, emptyPointI), ==, "FF0FFFFF2");
  TEST(geo::DE9IM(emptyPointI, lineXI), ==, "FFFFFF102");
  TEST(geo::DE9IM(lineXI, emptyPointI), ==, "FF1FF0FF2");
  TEST(geo::DE9IM(emptyPointI, polyXI), ==, "FFFFFF212");
  TEST(geo::DE9IM(polyXI, emptyPointI), ==, "FF2FF1FF2");
}

// _____________________________________________________________________________
static void testDE9IMatrixDim() {
  {
    DE9IMatrixDim m;

    TEST(m.getMatrix(), ==, 0);
    TEST(m.getMatrixDim(), ==, 0u);
    TEST(int(m.getDimLeft()), ==, 0);
    TEST(int(m.getDimRight()), ==, 0);
    TEST(m.toString(), ==, "FFFFFFFF2");

    TEST(m & DE9IMFilter("FFFFFFFF2"));
    TEST(m & FDISJOINT);
    TEST(!(m & DE9IMFilter("T********")));
  }

  {
    DE9IMatrixDim m(DE9IMatrix("20FF1F1F2"), 2, 1);

    TEST(m.getMatrix(), ==, 0x2207);
    TEST(m.getMatrixDim(), ==, 0x62207u);
    TEST(int(m.getDimLeft()), ==, 2);
    TEST(int(m.getDimRight()), ==, 1);
    TEST(m.toString(), ==, "20FF1F1F2");

    TEST(m & DE9IMFilter("20FF1F1F2"));
    TEST(m & DE9IMFilter("TT**T*T*2"));
    TEST(!(m & DE9IMFilter("20FF0F1F2")));
    TEST(!(m & FDISJOINT));
  }

  {
    DE9IMatrixDim m(0x62207u);

    TEST(m.getMatrix(), ==, 0x2207);
    TEST(m.getMatrixDim(), ==, 0x62207u);
    TEST(int(m.getDimLeft()), ==, 2);
    TEST(int(m.getDimRight()), ==, 1);
    TEST(m.toString(), ==, "20FF1F1F2");

    TEST(m & DE9IMFilter("20FF1F1F2"));
    TEST(m & DE9IMFilter("TT**T*T*2"));
    TEST(!(m & DE9IMFilter("20FF0F1F2")));
    TEST(!(m & FDISJOINT));
  }

  for (uint8_t a = 0; a < 3; a++) {
    for (uint8_t b = 0; b < 3; b++) {
      DE9IMatrixDim m(DE9IMatrixDim("212F01FF2", a, b).getMatrixDim());
      TEST(int(m.getDimLeft()), ==, int(a));
      TEST(int(m.getDimRight()), ==, int(b));
      TEST(m & DE9IMFilter("212F01FF2"));
    }
  }

  for (uint8_t a = 0; a < 3; a++) {
    for (uint8_t b = 0; b < 3; b++) {
      DE9IMatrixDim m("210F12FF2", a, b);
      DE9IMatrixDim t = m.transpose();
      TEST(t.toString(), ==, "2FF11F022");
      TEST(int(t.getDimLeft()), ==, int(b));
      TEST(int(t.getDimRight()), ==, int(a));
      TEST(t.transpose().getMatrixDim(), ==, m.getMatrixDim());
    }
  }

  // see https://en.wikipedia.org/wiki/DE-9IM, we need the left and right dim
  // for overlaps() and crosses()
  for (uint8_t a = 0; a < 3; a++) {
    for (uint8_t b = 0; b < 3; b++) {
      DE9IMatrixDim m1("1F1FFF1F2", a, b);
      DE9IMatrixDim m0("0F1FFF1F2", a, b);
      TEST(m1.overlaps(), ==, (a == b));
      TEST(m0.overlaps(), ==, (a == b && a != 1));
      TEST(m1.crosses(), ==, (a != b));
      TEST(m0.crosses(), ==, (a != b || a == 1));

      DE9IMatrixDim left("1F1FFFFF2", a, b);
      DE9IMatrixDim right("1FFFFF1F2", a, b);
      TEST(!left.overlaps());
      TEST(!right.overlaps());
      TEST(left.crosses(), ==, (a < b));
      TEST(right.crosses(), ==, (a > b));
    }
  }
}

// _____________________________________________________________________________
void GeoTest::testDE9IM() {
  {
    util::geo::DE9IMatrix de9im1 = "FFFFFFFF2";
    util::geo::DE9IMatrix de9im2 = "FFFFFFFF2";
    util::geo::DE9IMatrix de9im3 = "F1FFFFFF2";

    TEST(de9im1, ==, de9im2);
    TEST(de9im1, !=, de9im3);

    TEST(de9im1.toString(), ==, "FFFFFFFF2");
    TEST(de9im2.toString(), ==, "FFFFFFFF2");
    TEST(de9im3.toString(), ==, "F1FFFFFF2");

    de9im3.setTo(2, D2);
    TEST(de9im3.toString(), ==, "F12FFFFF2");

    de9im3.setTo(7, D1);
    TEST(de9im3.toString(), ==, "F12FFFF12");

    de9im3.setTo(4, D0);
    TEST(de9im3.toString(), ==, "F12F0FF12");

    de9im3.II(D0);
    TEST(de9im3.II(), ==, D0);
    TEST(de9im3.toString(), ==, "012F0FF12");

    de9im3.BB(D2);
    TEST(de9im3.BB(), ==, D2);
    TEST(de9im3.toString(), ==, "012F2FF12");

    util::geo::DE9IMatrix de9im4 = "FFFFFFFF2";
    util::geo::DE9IMatrix de9im5 = "F0FFFFFF2";
    auto a = de9im4;
    a.elementwiseMax(de9im5);
    TEST(a.toString(), ==, "F0FFFFFF2");

    util::geo::DE9IMatrix de9im6 = "000200002";

    auto c = de9im3;
    c.elementwiseMax(de9im5);
    TEST(c.toString(), ==, "012F2FF12");

    auto d = de9im3;
    d.elementwiseMax(de9im5).elementwiseMax(de9im6);
    TEST(d.toString(), ==, "012220012");

    util::geo::DE9IMatrix a1b = "1FFF0FFF2";
    util::geo::DE9IMatrix a2b = "FF1F00102";

    auto u1 = a1b;
    u1.uniteRowGeoms(a2b);
    TEST(u1.toString(), ==, "1F1F00FF2");
    TEST(u1.covers());

    auto u2 = a2b;
    u2.uniteRowGeoms(a1b);
    TEST(u2.toString(), ==, "1F1F00FF2");

    auto m = a1b;
    m.elementwiseMax(a2b);
    TEST(m.toString(), ==, "1F1F00102");
    TEST(!m.covers());
  }

  {
    util::geo::DE9IMFilter f1 = "F12******";
    util::geo::DE9IMFilter f2 = "012******";
    util::geo::DE9IMFilter f3 = "012*****1";
    util::geo::DE9IMFilter f4 = "012**T**T";
    util::geo::DE9IMFilter f5 = "012TTTTTT";
    util::geo::DE9IMFilter f6 = "TTTTTTTTT";
    util::geo::DE9IMatrix de9im1 = "F12222222";
    util::geo::DE9IMatrix de9im2 = "012222222";

    TEST(de9im1 & f1);
    TEST(!(de9im2 & f1));
    TEST(!(de9im1 & f2));
    TEST(!(de9im1 & f3));
    TEST(!(de9im2 & f3));
    TEST(!(de9im1 & f4));
    TEST(!(de9im1 & f5));
    TEST(!(de9im1 & f6));
    TEST(de9im2 & f6);
    TEST(de9im2 & f2);
    TEST(de9im2 & f4);
    TEST(de9im2 & f5);

    TEST(util::geo::DE9IMatrix("FFFF1FFF2") &
         util::geo::DE9IMFilter("****T****"));
    TEST(!(util::geo::DE9IMatrix("FFFF1FFF2") &
           util::geo::DE9IMFilter("***T*****")));
    TEST(!(util::geo::DE9IMatrix("FFFF1FFF2") &
           util::geo::DE9IMFilter("***TT*****")));
    TEST((util::geo::DE9IMatrix("FFFF1FFF2") &
          util::geo::DE9IMFilter("****T****T")));
    TEST((util::geo::DE9IMatrix("FFFF1FFF2") &
          util::geo::DE9IMFilter("****T***2")));

    TEST((util::geo::DE9IMatrix("2FFF1FFF2") &
          util::geo::DE9IMFilter("T***T***2")));
    TEST(!(util::geo::DE9IMatrix("2FFF1FFF2") &
           util::geo::DE9IMFilter("TT**T***2")));
    TEST((util::geo::DE9IMatrix("20FF1FFF2") &
          util::geo::DE9IMFilter("TT**T***2")));
    TEST(!(util::geo::DE9IMatrix("20FF1F1F2") &
           util::geo::DE9IMFilter("TT**T*2*2")));
    TEST(!(util::geo::DE9IMatrix("20FF1F1F2") &
           util::geo::DE9IMFilter("TT**T*0*2")));
    TEST((util::geo::DE9IMatrix("20FF1F1F2") &
          util::geo::DE9IMFilter("TT**T*T*2")));
    TEST((util::geo::DE9IMatrix("20FF1F1F2") &
          util::geo::DE9IMFilter("TT**T*1*2")));

    TEST((util::geo::DE9IMatrix("20FF1F1F2") &
          util::geo::DE9IMFilter("20FF1F1F2")));
    TEST((util::geo::DE9IMatrix("20FF1F1F2") &
          util::geo::DE9IMFilter("2*FF1F1F2")));
    TEST((util::geo::DE9IMatrix("20FF1F1F2") &
          util::geo::DE9IMFilter("2*FF1F1*2")));

    TEST(!(util::geo::DE9IMatrix("20FF1F1F2") &
           util::geo::DE9IMFilter("20FF0F1F2")));
    TEST((util::geo::DE9IMatrix("222222222") &
          util::geo::DE9IMFilter("222222222")));
    TEST((util::geo::DE9IMatrix("222222222") &
          util::geo::DE9IMFilter("*********")));
    TEST((util::geo::DE9IMatrix("222222222") &
          util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST((util::geo::DE9IMatrix("111111111") &
          util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST((util::geo::DE9IMatrix("000000000") &
          util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST(!(util::geo::DE9IMatrix("0000F0000") &
           util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST(!(util::geo::DE9IMatrix("0F0F0F0F0") &
           util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST((util::geo::DE9IMatrix("0F0F0F0F0") &
          util::geo::DE9IMFilter("TFTFTFTFT")));
    TEST(!(util::geo::DE9IMatrix("0F0F0F0F0") &
           util::geo::DE9IMFilter("FTFTFTFTF")));
    TEST(!(util::geo::DE9IMatrix("1F1F1F1F1") &
           util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST((util::geo::DE9IMatrix("1F1F1F1F1") &
          util::geo::DE9IMFilter("TFTFTFTFT")));
    TEST(!(util::geo::DE9IMatrix("1F1F1F1F1") &
           util::geo::DE9IMFilter("FTFTFTFTF")));
    TEST(!(util::geo::DE9IMatrix("2F2F2F2F2") &
           util::geo::DE9IMFilter("TTTTTTTTT")));
    TEST((util::geo::DE9IMatrix("2F2F2F2F2") &
          util::geo::DE9IMFilter("TFTFTFTFT")));
    TEST(!(util::geo::DE9IMatrix("2F2F2F2F2") &
           util::geo::DE9IMFilter("FTFTFTFTF")));

    TEST(util::geo::DE9IMFilter("FTFTFTFT*").toString(), ==, "FTFTFTFT*");
    TEST(util::geo::DE9IMFilter("FTFTFTFT2").toString(), ==, "FTFTFTFT2");
    TEST(util::geo::DE9IMFilter("FTFTFTFT1").toString(), ==, "FTFTFTFT1");
    TEST(util::geo::DE9IMFilter("FTFTFTFT0").toString(), ==, "FTFTFTFT0");
    TEST(util::geo::DE9IMFilter("TTTTTTTTT").toString(), ==, "TTTTTTTTT");
    TEST(util::geo::DE9IMFilter("*********").toString(), ==, "*********");
    TEST(util::geo::DE9IMFilter("****1****").toString(), ==, "****1****");
    TEST(util::geo::DE9IMFilter("T*T*T*T*T").toString(), ==, "T*T*T*T*T");
  }

  {
    auto a = lineFromWKT<int>("LINESTRING(1 1, 2 2)");
    auto b = lineFromWKT<int>("LINESTRING(0 0, 4 4)");
    XSortedLine<int> ax(a);
    XSortedLine<int> bx(b);

    TEST(std::get<0>(geo::intersectsCovers(ax, bx)));
    TEST(std::get<1>(geo::intersectsCovers(ax, bx)));

    auto de9im = geo::DE9IM(ax, bx);
    TEST(de9im, ==, "1FF0FF102");

    de9im = geo::DE9IM(bx, ax);
    TEST(de9im, ==, "101FF0FF2");
  }

  {
    auto a = lineFromWKT<int>("LINESTRING(-4 -1,1 -3,6 -3,6 5)");
    auto b = lineFromWKT<int>("LINESTRING(-2 -3,8 -5,2 3,6 0)");
    XSortedLine<int> ax(a);
    XSortedLine<int> bx(b);

    TEST(geo::DE9IM(ax, bx), ==, "001FF0102");
    TEST(geo::DE9IM(bx, ax), ==, "0F10F0102");
  }

  {
    auto a = lineFromWKT<int>("LINESTRING(0 -4,1 -3,2 0,3 0)");
    auto b = lineFromWKT<int>("LINESTRING(0 4,1 -5,2 1,9 -6)");
    XSortedLine<int> ax(a);
    XSortedLine<int> bx(b);

    TEST(geo::DE9IM(ax, bx), ==, "0F10F0102");
    TEST(geo::DE9IM(bx, ax), ==, "001FF0102");
  }

  {
    auto a = lineFromWKT<int>("LINESTRING(-1 1,4 -4,-6 3)");
    auto b = lineFromWKT<int>("LINESTRING(-2 -5,-1 0,1 -1)");
    XSortedLine<int> ax(a);
    XSortedLine<int> bx(b);

    TEST(geo::DE9IM(ax, bx), ==, "001FF0102");
    TEST(geo::DE9IM(bx, ax), ==, "0F10F0102");
  }

  {
    auto a = lineFromWKT<int>("LINESTRING(1 -1,-2 -6,0 -2,1 0)");
    auto b = polygonFromWKT<int>("POLYGON((-2 -3,8 -2,8 4,7 3,-2 -3))");
    XSortedLine<int> ax(a);
    XSortedPolygon<int> bx(b);

    TEST(std::get<4>(geo::intersectsLinePoly(
        ax.rawLine(), bx.getOuter().rawRing(), ax.getMaxSegLen(),
        bx.getOuter().getMaxSegLen(), ax.boundingBox(),
        bx.getOuter().boundingBox(), 0, 0)));
    TEST(geo::DE9IM(ax, bx), ==, "101F00212");
    TEST(geo::DE9IM(bx, ax), ==, "1F2001102");
  }

  testDE9IMEmpty();
  testDE9IMatrixDim();
}
