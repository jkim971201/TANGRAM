#include <memory>

namespace busroute
{

class TrackSegment;
typedef std::shared_ptr<TrackSegment> TrackSegmentPtr;

class WirePath
{
  public:

  WirePath() {}
  WirePath(int _x1, int _y1, int _x2, int _y2, int _layer, TrackSegmentPtr _track_seg = nullptr)
    : x1(_x1), y1(_y1), x2(_x2), y2(_y2), layer(_layer), track_seg(_track_seg)
  {
    if(x1 > x2 || y1 > y2)
    {
      std::swap(x1, x2);
      std::swap(y1, y2);
    }
  }

  int x1;
  int y1;
  int x2;
  int y2;
  int layer;
  TrackSegmentPtr track_seg;
};

}
