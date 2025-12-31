#ifndef GEOMETRY_H
#define GEOMETRY_H

#include "BoostGeometry.h"

namespace busroute
{

void expandParallelogram(int spacing_h, int spacing_v, IlpPolygon& poly);

void sortInClockWise(std::vector<BgPoint>& points);

bool checkCross(const Track* const t1, const Track* const t2);

BgPoint getTrackIntersection(const Track* const t1, const Track* const t2);

BgBox makeBoxFromPolygon(const BgPolygon& poly);

BgPolygon makePolygonFromBox(const BgBox& box);

}

#endif


