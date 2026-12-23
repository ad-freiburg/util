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
static void testDE9IMMaxDims() {
  TEST(DE9IMatrix().getMaxLeftDim(), ==, -1);
  TEST(DE9IMatrix().getMaxRightDim(), ==, -1);

  // left geometry empty
  TEST(DE9IMatrix("FFFFFF102").getMaxLeftDim(), ==, -1);
  TEST(DE9IMatrix("FFFFFF102").getMaxRightDim(), ==, 1);

  // each entry of the interior row / column is considered
  TEST(DE9IMatrix("2FFFFFFF2").getMaxLeftDim(), ==, 2);
  TEST(DE9IMatrix("2FFFFFFF2").getMaxRightDim(), ==, 2);
  TEST(DE9IMatrix("F1FFFFFF2").getMaxLeftDim(), ==, 1);
  TEST(DE9IMatrix("F1FFFFFF2").getMaxRightDim(), ==, -1);
  TEST(DE9IMatrix("FFF1FFFF2").getMaxLeftDim(), ==, -1);
  TEST(DE9IMatrix("FFF1FFFF2").getMaxRightDim(), ==, 1);
  TEST(DE9IMatrix("FF1FF0212").getMaxLeftDim(), ==, 1);
  TEST(DE9IMatrix("FF1FF0212").getMaxRightDim(), ==, 2);

  // the boundary and exterior entries are not
  TEST(DE9IMatrix("0FFF22F22").getMaxLeftDim(), ==, 0);
  TEST(DE9IMatrix("0FFF22F22").getMaxRightDim(), ==, 0);

  TEST(DE9IMatrix("FF1FF0212").transpose().getMaxLeftDim(), ==, 2);
  TEST(DE9IMatrix("FF1FF0212").transpose().getMaxRightDim(), ==, 1);

  const char* dims = "012";
  for (int a = 0; a < 3; a++) {
    for (int b = 0; b < 3; b++) {
      std::string both = "0FFFFFFF2";
      both[2] = dims[a];
      both[6] = dims[b];
      DE9IMatrix m0(both);
      TEST(m0.getMaxLeftDim(), ==, a);
      TEST(m0.getMaxRightDim(), ==, b);
      TEST(m0.overlaps(), ==, (a == b && a != 1));
      TEST(m0.crosses(), ==, (a != b || a == 1));
    }
  }

  TEST(DE9IMatrix("1F1FFF1F2").overlaps());
  TEST(!DE9IMatrix("1F1FFF1F2").crosses());

  TEST(!DE9IMatrix("1FF0FF212").overlaps());
  TEST(!DE9IMatrix("1FF0FF212").crosses());
  TEST(!DE9IMatrix("212FF1FF2").overlaps());
  TEST(!DE9IMatrix("212FF1FF2").crosses());
  TEST(!DE9IMatrix("FF1FF0102").overlaps());
  TEST(!DE9IMatrix("FF1FF0102").crosses());
  TEST(!DE9IMatrix().overlaps());
  TEST(!DE9IMatrix().crosses());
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
    util::geo::DE9IMatrix m("1FF0FF212");

    TEST(m & DE9IMFilter("T*F**F***@12"));
    TEST(DE9IMFilter("T*F**F***@12") & m);
    TEST(m & DE9IMFilter(std::string("T*F**F***@12")));
    TEST(m & DE9IMFilter("T*F**F***@1*"));
    TEST(m & DE9IMFilter("T*F**F***@*2"));
    TEST(m & DE9IMFilter("T*F**F***@**"));
    TEST(m & DE9IMFilter());

    TEST(!(m & DE9IMFilter("T*F**F***@21")));
    TEST(!(m & DE9IMFilter("T*F**F***@11")));
    TEST(!(m & DE9IMFilter("T*F**F***@22")));
    TEST(!(m & DE9IMFilter("*********@0*")));
    TEST(!(m & DE9IMFilter("*********@*0")));

    TEST(!(m & DE9IMFilter("F********@12")));
    TEST(!(m & DE9IMFilter("F********@**")));

    TEST(m.transpose() & DE9IMFilter("T*****FF*@21"));
    TEST(!(m.transpose() & DE9IMFilter("T*****FF*@12")));

    TEST(m & "T*F**F***@12");
    TEST(!(m & "T*F**F***@21"));

    TEST(m & "T*F**F***");
    TEST(!(m & "F*F**F***"));
    TEST(m & DE9IMFilter("T*F**F***"));
    TEST(DE9IMFilter("T*F**F***").toString(), ==, "T*F**F***");
    TEST(DE9IMFilter("012**T**T").toString(), ==, "012**T**T");

    TEST(DE9IMFilter("T*F**F***@12").toString(), ==, "T*F**F***@12");
    TEST(DE9IMFilter("T*F**F**2@*0").toString(), ==, "T*F**F**2@*0");
    TEST(DE9IMFilter().toString(), ==, "*********");
    TEST(DE9IMFilter("").toString(), ==, "*********");
    TEST(DE9IMFilter("1").toString(), ==, "1********");
    TEST(DE9IMFilter("12").toString(), ==, "12*******");
    TEST(DE9IMFilter("@12").toString(), ==, "*********@12");
    TEST(DE9IMFilter("T@12").toString(), ==, "T********@12");
    TEST(DE9IMFilter("T********@").toString(), ==, "T********");
    TEST(DE9IMFilter("T********@1").toString(), ==, "T********@1*");

    TEST(DE9IMFilter("T********@12") == DE9IMFilter("T********@12"));
    TEST(DE9IMFilter("T********@12") != DE9IMFilter("T********@*2"));
    TEST(DE9IMFilter("T********@12") != DE9IMFilter("T********@1*"));
    TEST(DE9IMFilter("T********@12") != DE9IMFilter("F********@12"));
  }

  {
    typedef util::geo::DE9IMMultiFilter MultiFilter;
    util::geo::DE9IMatrix m("1FF0FF212");

    TEST(m & MultiFilter{"T*F**F***@12"});
    TEST(m & MultiFilter({"T*F**F***@12", "T********@21"}));
    TEST(m & MultiFilter({"T********@21", "T*F**F***@12"}));
    TEST(MultiFilter({"T********@21", "T*F**F***@12"}) & m);
    TEST(m & MultiFilter({"T********@21", "T*F**F***"}));

    TEST(!(m & MultiFilter{"T********@21"}));
    TEST(!(m & MultiFilter({"T********@21", "F********@12"})));
    TEST(!(m & MultiFilter()));

    std::vector<util::geo::DE9IMFilter> filters = {"T********@21",
                                                   "T********@12"};
    TEST(m & MultiFilter(filters));

    TEST(MultiFilter().toString(), ==, "");
    TEST(MultiFilter{"T*F**F***@12"}.toString(), ==, "T*F**F***@12");
    TEST(MultiFilter({"T*F**F***@12", "T********"}).toString(), ==,
         "T*F**F***@12|T********");

    TEST(m & MultiFilter("T*F**F***@12"));
    TEST(m & MultiFilter("T********@21|T*F**F***@12"));
    TEST(m & MultiFilter("T********@21|T*F**F***"));
    TEST(m & std::string("T*F**F***@12"));
    TEST(!(m & MultiFilter("T********@21|F********@12")));
    TEST(!(m & MultiFilter("T********@21|")));
    TEST(!(m & MultiFilter("")));

    TEST(MultiFilter("").toString(), ==, "");
    TEST(MultiFilter("T*F**F***@12|T********").toString(), ==,
         "T*F**F***@12|T********");
    TEST(MultiFilter("|T*F**F***@12||T********@*1|").toString(), ==,
         "T*F**F***@12|T********@*1");
    TEST(MultiFilter("T@1|2|T@|1").toString(), ==,
         "T********@1*|2********|T********|1********");

    MultiFilter overlaps("T*T***T**@00|T*T***T**@22|1*T***T**@11");
    MultiFilter crosses(
        "T*T******@01|T*T******@02|T*T******@12|T*****T**@10|T*****T**@20|"
        "T*****T**@21|0********@11");
    for (uint32_t i = 0; i <= 0xFFFF; i++) {
      util::geo::DE9IMatrix de9im(static_cast<uint16_t>(i));
      TEST(de9im & overlaps, ==, de9im.overlaps());
      TEST(de9im & crosses, ==, de9im.crosses());
      TEST(de9im & util::geo::FEQUALS, ==, de9im.equals());
      TEST(de9im & util::geo::FCONTAINS, ==, de9im.contains());
      TEST(de9im & util::geo::FWITHIN, ==, de9im.within());
      TEST(de9im & util::geo::FTOUCHES, ==, de9im.touches());
      TEST(de9im & util::geo::FINTERSECTS, ==, de9im.intersects());
      TEST(de9im & util::geo::FCOVERS, ==, de9im.covers());
      TEST(de9im & util::geo::FCOVEREDBY, ==, de9im.coveredBy());
      TEST(de9im & util::geo::FOVERLAPS, ==, de9im.overlaps());
      TEST(de9im & util::geo::FCROSSES, ==, de9im.crosses());
    }

    TEST(MultiFilter(std::string("T*F**F***@12|F********")).toString(), ==,
         "T*F**F***@12|F********");

    util::geo::DE9IMFilter single("T*F**F***@12");
    MultiFilter fromSingle = single;
    TEST(fromSingle.toString(), ==, "T*F**F***@12");
    TEST(m & fromSingle);
    TEST(fromSingle == single);
    TEST(single == fromSingle);
    TEST(!(fromSingle == DE9IMFilter("T*F**F***")));
    TEST(!(MultiFilter("T*F**F***@12|F********") == single));
    TEST(!(MultiFilter() == single));
    TEST(fromSingle != DE9IMFilter("T*F**F***"));
    TEST(DE9IMFilter("T*F**F***") != fromSingle);
    TEST(!(fromSingle != single));

    TEST(MultiFilter("T@12|F") == MultiFilter("T********@12|F********"));
    TEST(!(MultiFilter("T@12|F") != MultiFilter("T********@12|F********")));
    TEST(MultiFilter("T@12|F") != MultiFilter("T@21|F"));
    TEST(MultiFilter("T|F") != MultiFilter("T"));
    TEST(MultiFilter("T|F") != MultiFilter("F|T"));
    TEST(MultiFilter() == MultiFilter(""));

    MultiFilter assigned("T");
    assigned = std::string("T@12|F");
    TEST(assigned.toString(), ==, "T********@12|F********");
    assigned = "F|T@21";
    TEST(assigned.toString(), ==, "F********|T********@21");
    assigned = {"T", "F"};
    TEST(assigned.toString(), ==, "T********|F********");
    TEST_THROWS(std::invalid_argument, assigned = "F|0|F|0|F|0|F|0");
    TEST(assigned.toString(), ==, "T********|F********");
    assigned = single;
    TEST(assigned == single);
    assigned = "";
    TEST(assigned == MultiFilter());
    TEST(m & single);

    MultiFilter interior("1FF******|0FF******");
    TEST(interior.minInteriorDim(), ==, 0);
    TEST(interior.minLeftInteriorDim(), ==, 0);
    TEST(interior.minRightInteriorDim(), ==, 0);
    TEST(interior.maxLeftInteriorDim(), ==, 1);

    MultiFilter interiorRight("1**F**F**|0**F**F**");
    TEST(interiorRight.maxRightInteriorDim(), ==, 1);
    TEST(MultiFilter("1FFF**F**|0FFF**F**").maxInteriorDim(), ==, 1);

    MultiFilter boundary("*1*1F****|*0*0F****");
    TEST(boundary.minBoundaryDim(), ==, 0);
    TEST(boundary.minLeftBoundaryDim(), ==, 0);
    TEST(boundary.minRightBoundaryDim(), ==, 0);
    TEST(MultiFilter("***1*****|*********").minLeftBoundaryDim(), ==, -1);

    TEST(MultiFilter("********1|********0").maxExteriorDim(), ==, 1);

    TEST(DE9IMFilter("***1*****").minRightInteriorDim(), ==, 1);
    TEST(DE9IMFilter("******2**").minRightInteriorDim(), ==, 2);
    TEST(DE9IMFilter("****1**1*").minRightInteriorDim(), ==, -1);

    DE9IMFilter withDims("T********@12");
    TEST(withDims.minLeftInteriorDim(), ==, 1);
    TEST(withDims.maxLeftInteriorDim(), ==, 1);
    TEST(withDims.minRightInteriorDim(), ==, 2);
    TEST(withDims.maxRightInteriorDim(), ==, 2);
    TEST(withDims.minInteriorDim(), ==, 1);
    TEST(withDims.maxInteriorDim(), ==, 2);
    TEST(DE9IMFilter("T********@1*").minRightInteriorDim(), ==, -1);

    TEST(MultiFilter("T********@12|T********@01").minLeftInteriorDim(), ==, 0);
    TEST(MultiFilter("T********@12|T********@01").maxLeftInteriorDim(), ==, 1);
    TEST(MultiFilter("T********@12|T********@01").minRightInteriorDim(), ==, 1);

    TEST(MultiFilter().minInteriorDim(), ==, 3);
    TEST(MultiFilter().maxInteriorDim(), ==, -1);

    TEST(m & MultiFilter("F|0|F|0|F|0|T"));
    TEST_THROWS(std::invalid_argument, MultiFilter("F|0|F|0|F|0|F|0"));
    TEST_THROWS(std::invalid_argument,
                MultiFilter({"F", "0", "F", "0", "F", "0", "F", "0"}));
    std::vector<util::geo::DE9IMFilter> tooMany = {"F", "0", "F", "0",
                                                   "F", "0", "F", "0"};
    TEST_THROWS(std::invalid_argument, MultiFilter(tooMany));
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
  testDE9IMMaxDims();
}
