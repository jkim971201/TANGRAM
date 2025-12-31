#include "Ilp.h"

#include "objects/Layer.h"
#include "objects/Track.h"

#include <set>
#include <array>
#include <vector>
#include <limits>
#include <algorithm>
#include <cstdio>

namespace busroute
{

// This is the most stupid code I've ever coded,
// but cannot come up with better idea...
void expandParallelogram(int spacing_h, int spacing_v, IlpPolygon& poly)
{
  BgPoint pt1 = poly.polygon.outer()[0];
  BgPoint pt2 = poly.polygon.outer()[1];
  BgPoint pt3 = poly.polygon.outer()[2];
  BgPoint pt4 = poly.polygon.outer()[3];

  int x1 = pt1.x();
  int y1 = pt1.y();

  int x2 = pt2.x();
  int y2 = pt2.y();

  int x3 = pt3.x();
  int y3 = pt3.y();

  int x4 = pt4.x();
  int y4 = pt4.y();

  std::set<int> x_set({x1, x2, x3, x4});
  std::set<int> y_set({y1, y2, y3, y4});

  std::array<int, 4> x_arr = {x1, x2, x3, x4};
  std::array<int, 4> y_arr = {y1, y2, y3, y4};

  std::array<BgPoint, 4> point_array = {pt1, pt2, pt3, pt4};

  // Default sorting rule is increasing order.
  std::sort(x_arr.begin(), x_arr.end());
  std::sort(y_arr.begin(), y_arr.end());

  BgPoint new_x1, new_x2, new_y1, new_y2;
  if(x_set.size() == 2 && y_set.size() == 2)
  {
    int x_left  = x_arr[0];
    int x_right = x_arr[3];
    int y_below = y_arr[0];
    int y_above = y_arr[3];

    int x1;
    int y1;
    int x2;
    int y2;

    for(int i = 0; i < 3; i++)
    {
      for(int j = i + 1; j < 4; j++)
      {
        if(x_arr[i] == x_arr[j] && y_arr[i] == y_arr[j])
        {
          if(x_arr[i] == x_left)
          {
            x1 = x_left;
            y1 = y_arr[i];
          }
          if(x_arr[i] == x_right)
          {
            x2 = x_right;
            y2 = y_arr[i];
          }
        }
      }
    }

    int new_x1 = x1 - spacing_h;
    int new_y1 = y1 < y2 ? y1 - spacing_v : y1 + spacing_v;

    int new_x2 = x1 + spacing_h;
    int new_y2 = y1 < y2 ? y1 - spacing_v : y1 + spacing_v;

    int new_x3 = x2 + spacing_h;
    int new_y3 = y1 < y2 ? y2 + spacing_v : y2 - spacing_v;

    int new_x4 = x2 - spacing_h;
    int new_y4 = y1 < y2 ? y2 + spacing_v : y2 - spacing_v;

    point_array[0] = BgPoint(new_x1, new_y1);
    point_array[1] = BgPoint(new_x2, new_y2);
    point_array[2] = BgPoint(new_x3, new_y3);
    point_array[3] = BgPoint(new_x4, new_y4);
  }
  else if(x_set.size() == 2)
  {
    int x_left  = x_arr[0];
    int x_right = x_arr[3];

    int y_min_left;
    int y_max_left;

    int y_min_right;
    int y_max_right;

    for(int i = 0; i < 3; i++)
    {
      for(int j = i + 1; j < 4; j++)
      {
        if(x_arr[i] == x_arr[j])
        {
          if(x_arr[i] == x_left)
          {
            y_min_left = std::min(y_arr[i], y_arr[j]);
            y_max_left = std::max(y_arr[i], y_arr[j]);
          }
          if(x_arr[i] == x_right)
          {
            y_min_right = std::min(y_arr[i], y_arr[j]);
            y_max_right = std::max(y_arr[i], y_arr[j]);
          }
        }
      }
    }

    for(int pt_idx = 0; pt_idx < 4; pt_idx++)
    {
      BgPoint& pt = point_array[pt_idx];
      int pt_x = pt.x();
      int pt_y = pt.y();

      if(pt_x == x_left)
      {
        if(pt_y == y_min_left)
        {
          pt_x -= spacing_h;
          pt_y -= spacing_v;
        }
        else if(pt_y == y_max_left)
        {
          pt_x -= spacing_h;
          pt_y += spacing_v;
        }
      }
      else if(pt_x == x_right)
      {
        if(pt_y == y_min_right)
        {
          pt_x += spacing_h;
          pt_y -= spacing_v;
        }
        else if(pt_y == y_max_right)
        {
          pt_x += spacing_h;
          pt_y += spacing_v;
        }
      }
      else
        assert(0);
      pt = BgPoint(pt_x, pt_y);
    }
  }
  else if(y_set.size() == 2)
  {
    int y_below = y_arr[0];
    int y_above = y_arr[3];

    int x_min_below;
    int x_max_below;

    int x_min_above;
    int x_max_above;
    for(int i = 0; i < 3; i++)
    {
      for(int j = i + 1; j < 4; j++)
      {
        if(y_arr[i] == y_arr[j])
        {
          if(y_arr[i] == y_below)
          {
            x_min_below = std::min(x_arr[i], x_arr[j]);
            x_max_below = std::max(x_arr[i], x_arr[j]);
          }
          if(y_arr[i] == y_above)
          {
            x_min_above = std::min(x_arr[i], x_arr[j]);
            x_max_above = std::max(x_arr[i], x_arr[j]);
          }
        }
      }
    }

    for(int pt_idx = 0; pt_idx < 4; pt_idx++)
    {
      BgPoint& pt = point_array[pt_idx];
      int pt_x = pt.x();
      int pt_y = pt.y();

      if(pt_y == y_below)
      {
        if(pt_x == x_min_below)
        {
          pt_x -= spacing_h;
          pt_y -= spacing_v;
        }
        else if(pt_x == x_max_below)
        {
          pt_x += spacing_h;
          pt_y -= spacing_v;
        }
      }
      else if(pt_y == y_above)
      {
        if(pt_x == x_min_above)
        {
          pt_x -= spacing_h;
          pt_y += spacing_v;
        }
        else if(pt_x == x_max_above)
        {
          pt_x += spacing_h;
          pt_y += spacing_v;
        }
      }
      else
        assert(0);
      pt = BgPoint(pt_x, pt_y);
    }
  }
  else
  {
    printf("BgPoint 1 (%d, %d)\n", int(pt1.x()), int(pt1.y()));
    printf("BgPoint 2 (%d, %d)\n", int(pt2.x()), int(pt2.y()));
    printf("BgPoint 3 (%d, %d)\n", int(pt3.x()), int(pt3.y()));
    printf("BgPoint 4 (%d, %d)\n", int(pt4.x()), int(pt4.y()));
    assert(0);
  }

  BgPolygon new_poly;
  bg::append(new_poly.outer(), point_array[0]);
  bg::append(new_poly.outer(), point_array[1]);
  bg::append(new_poly.outer(), point_array[2]);
  bg::append(new_poly.outer(), point_array[3]);
  bg::append(new_poly.outer(), point_array[0]);

  poly.polygon = new_poly;
}

void sortInClockWise(std::vector<BgPoint>& points)
{
  double sum_x = 0.0;
  double sum_y = 0.0;

  constexpr double k_pi = std::numbers::pi;

  for(auto& pt : points)
  {
    sum_x += bg::get<0>(pt);
    sum_y += bg::get<1>(pt);
  }

  double center_x = sum_x / static_cast<double>(points.size());
  double center_y = sum_y / static_cast<double>(points.size());

  std::sort(points.begin(), points.end(),
    [&] (const BgPoint& p1, const BgPoint& p2)
    {
      double x1 = bg::get<0>(p1) - center_x;
      double y1 = bg::get<1>(p1) - center_y;

      double x2 = bg::get<0>(p2) - center_x;
      double y2 = bg::get<1>(p2) - center_y;

      double angle1 = std::atan2(y1, x1);
      angle1 = y1 < 0.0 ? angle1 + 2.0 * k_pi : angle1;

      double angle2 = std::atan2(y2, x2);
      angle2 = y2 < 0.0 ? angle2 + 2.0 * k_pi : angle2;

      return angle1 > angle2;
    });
}

bool checkCross(const Track* const t1, const Track* const t2)
{
  int lx1 = t1->getLx();
  int ly1 = t1->getLy();
  int ux1 = t1->getUx();
  int uy1 = t1->getUy();

  int lx2 = t2->getLx();
  int ly2 = t2->getLy();
  int ux2 = t2->getUx();
  int uy2 = t2->getUy();

  BgSegment seg1(BgPoint(lx1, ly1), BgPoint(ux1, uy1));
  BgSegment seg2(BgPoint(lx2, ly2), BgPoint(ux2, uy2));

  if(bg::intersects(seg1, seg2) == true)
    return true;
  else
    return false;
}

BgPoint getTrackIntersection(const Track* const t1, const Track* const t2)
{
  assert(t1->isVertical() != t2->isVertical());

  int x_intersect = 0;
  int y_intersect = 0;
  if(t1->isVertical() && !t2->isVertical())
  {
    x_intersect = t1->getLx();
    y_intersect = t2->getLy();
  }
  else if(!t1->isVertical() && t2->isVertical())
  {
    x_intersect = t2->getLx();
    y_intersect = t1->getLy();
  }

  return BgPoint(x_intersect, y_intersect);
}

BgBox makeBoxFromPolygon(const BgPolygon& poly)
{
  int bbox_lx = std::numeric_limits<int>::max();
  int bbox_ly = std::numeric_limits<int>::max();
  int bbox_ux = 0;
  int bbox_uy = 0;

  for(const auto& pt : poly.outer())
  {
    int temp_x = static_cast<int>(pt.x());
    int temp_y = static_cast<int>(pt.y());
    bbox_lx = std::min(temp_x, bbox_lx);
    bbox_ly = std::min(temp_y, bbox_ly);
    bbox_ux = std::max(temp_x, bbox_ux);
    bbox_uy = std::max(temp_y, bbox_uy);
  }

  BgBox bbox_poly(BgPoint(bbox_lx, bbox_ly), BgPoint(bbox_ux, bbox_uy));
  return bbox_poly;
}

BgPolygon makePolygonFromBox(const BgBox& box)
{
  const int box_lx = bg::get<0, 0>(box);
  const int box_ly = bg::get<0, 1>(box);
  const int box_ux = bg::get<1, 0>(box);
  const int box_uy = bg::get<1, 1>(box);

  BgPoint pt1(box_lx, box_ly);
  BgPoint pt2(box_ux, box_ly);
  BgPoint pt3(box_ux, box_uy);
  BgPoint pt4(box_lx, box_uy);

  BgPolygon new_poly;
  std::array<BgPoint, 4> point_array = {pt1, pt2, pt3, pt4};

  bg::append(new_poly.outer(), point_array[0]);
  bg::append(new_poly.outer(), point_array[1]);
  bg::append(new_poly.outer(), point_array[2]);
  bg::append(new_poly.outer(), point_array[3]);
  bg::append(new_poly.outer(), point_array[0]);

  return new_poly;
}

}
