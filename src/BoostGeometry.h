#ifndef BOOST_GEOMETRY_H
#define BOOST_GEOMETRY_H

#include <boost/geometry.hpp>
#include <boost/icl/interval_set.hpp>
#include <boost/icl/interval_base_map.hpp>
#include <boost/icl/interval_map.hpp>

namespace bi  = boost::icl;
namespace bg  = boost::geometry;
namespace bgi = boost::geometry::index;

typedef bi::interval<int> BgInterval;
typedef bi::interval_set<int> BgIntervalSet;
// int makes negative_overflow of boost library.
// so we should use double here.
typedef bg::model::d2::point_xy<double, bg::cs::cartesian> BgPoint;
typedef bg::model::box<BgPoint> BgBox;
typedef bg::model::segment<BgPoint> BgSegment;
typedef bg::model::polygon<BgPoint> BgPolygon;

template <typename T, typename Key>
using RTree = bgi::rtree<std::pair<T, Key>, bgi::quadratic<16>>;

#endif
