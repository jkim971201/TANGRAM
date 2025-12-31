#ifndef RTREE_H
#define RTREE_H

#include <memory>
#include <vector>
#include <unordered_map>

#include "BoostGeometry.h"
#include "Router.h"

namespace busroute
{

using RTreeN = RTree<BgBox,     Net*>;
using RTreeO = RTree<BgBox,     const Obstacle*>;
using RTreeT = RTree<BgSegment, TrackSegmentPtr>;

using NetQuery      = std::vector<std::pair<BgBox,     Net*>>;
using ObstacleQuery = std::vector<std::pair<BgBox,     const Obstacle*>>;
using TrackQuery    = std::vector<std::pair<BgSegment, TrackSegmentPtr>>;

struct Interval
{
  BgIntervalSet non_blank;
  std::vector<std::pair<BgSegment, TrackSegmentPtr>> segments;
  const Track* track = nullptr;

  Interval() {}
  Interval(const Track* _t) : track(_t) {}
};

class RTreeWrapper
{
  public:

    RTreeWrapper(int numLayer);
    ~RTreeWrapper() {}

    //void ripupWire(Net* net, WirePath* wire_path);
    void ripupWire(Net* net, int l, int x1, int y1, int x2, int y2, TrackSegmentPtr track_seg);
    void insertWire(Net* net, int l, int x1, int y1, int x2, int y2);
    void insertObstacle(const Obstacle* obs);
    void insertTrack(const Track* track); 
    // What this function actually does is making TrackSegmentPtr inside RTree.

    std::set<TrackSegmentPtr> findTrackSegmentOverlapPin(const Pin* pin) const;
    std::vector<TrackSegmentPtr> findTrackSegmentIntersect(int target_layer, const BgSegment& seg) const;
    std::vector<Net*> findNetsInRegion(int layer, int lx, int ly, int ux, int uy) const;

    // Functions below will be removed soon.
    const Track* findTrackOverlap(const Pin* pin) const;
    std::vector<const Track*> findTracksIntersect(int layer, const Track* track) const;
    std::vector<const Track*> findTracksInRegion(int layer, int lx, int ly, int ux, int uy) const;

    bool checkSpacingRule(Net* net, int l, int lx, int ly, int ux, int uy, int width, int spacing) const;
    bool checkCollisionWithObstacle(int l, int lx, int ly, int ux, int uy, int width, int spacing) const;

    ObstacleQuery getIntersectObstacles(int l, int lx, int ly, int ux, int uy, int width, int spacing) const;

  private:

    std::vector<RTreeN> rtreeN_;
    std::vector<RTreeT> rtreeT_;
    std::vector<RTreeO> rtreeO_;

    Interval* getTrackInterval(const Track* track);

    void deleteTrackSegment(int x1, int y1, int x2, int y2, TrackSegmentPtr track_seg);

    std::unordered_map<const Track*, Interval> track2interval_;
};

}

#endif
