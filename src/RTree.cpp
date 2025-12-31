#include <cstdio>
#include <iostream>

#include "RTree.h"

namespace busroute
{

RTreeWrapper::RTreeWrapper(int num_layer)
{
  rtreeT_.resize(num_layer);
  rtreeO_.resize(num_layer);
  rtreeN_.resize(num_layer);
}

void
RTreeWrapper::ripupWire(Net* net, 
                        int layer, 
                        int bbox_lx, int bbox_ly, int bbox_ux, int bbox_uy,
                        TrackSegmentPtr track_seg)
{
  // 1. Remove Metal in Net RTree
  const Track* track = track_seg->getTrack();
  auto& net_rtree = rtreeN_.at(layer);
  BgBox metal_bbox(BgPoint(bbox_lx, bbox_ly), BgPoint(bbox_ux, bbox_uy));
  net_rtree.remove({metal_bbox, net});

  //printf("Remove BBox -- Layer : %d (%d, %d) - (%d, %d)\n", 
  //    layer, bbox_lx, bbox_ly, bbox_ux, bbox_uy);

  // 2. Reset TrackSegments in Track RTree
  Interval* interval = getTrackInterval(track);
  auto& segments = interval->segments;

  auto& rtree_for_layer = rtreeT_.at(layer);
  for(auto& [boost_seg, track_seg] : segments)
  {
    //printf("Original BoostSeg -- (%d, %d) - (%d, %d)\n", 
    //    int(bg::get<0, 0>(boost_seg)), int(bg::get<0, 1>(boost_seg)),
    //    int(bg::get<1, 0>(boost_seg)), int(bg::get<1, 1>(boost_seg)) );
    rtree_for_layer.remove({boost_seg, track_seg});
  }
  segments.clear();

  // 3. Restore Interval
  bool is_vertical = track->isVertical();
  int wire_min = is_vertical ? bbox_ly : bbox_lx;
  int wire_max = is_vertical ? bbox_uy : bbox_ux;
  interval->non_blank += BgInterval::closed(wire_min, wire_max);
  // printf("Insert BoostSegment -- Layer : %d (%d, %d)\n", layer, wire_min, wire_max);

  // 4. Synchronize RTree and Interval
  int offset = track->getOffset();
  auto itr = interval->non_blank.begin();
  while(itr != interval->non_blank.end())
  {
    BgSegment boost_seg 
      = is_vertical ? BgSegment(BgPoint(offset, itr->lower()), BgPoint(offset, itr->upper()))
                    : BgSegment(BgPoint(itr->lower(), offset), BgPoint(itr->upper(), offset));

    int seg_x1 = bg::get<0, 0>(boost_seg);
    int seg_y1 = bg::get<0, 1>(boost_seg);
    int seg_x2 = bg::get<1, 0>(boost_seg);
    int seg_y2 = bg::get<1, 1>(boost_seg);

    TrackSegmentPtr new_track_seg 
      = std::make_shared<TrackSegment>(boost_seg, track);

    // To avoid zero length track segment
    if(seg_x1 != seg_x2 || seg_y1 != seg_y2)
    {
      //printf("Insert TrackSegment -- Layer : %d (%d, %d) - (%d, %d) Pointer : %p\n", 
      //    layer, seg_x1, seg_y1, seg_x2, seg_y2, new_track_seg.get());
      rtree_for_layer.insert({boost_seg, new_track_seg});
      segments.push_back({boost_seg, new_track_seg});
    }
    itr++;
  }
}

void
RTreeWrapper::insertWire(Net* net, 
                         int layer, 
                         int bbox_lx, int bbox_ly, int bbox_ux, int bbox_uy)
{
  if(bbox_lx > bbox_ux) std::swap(bbox_lx, bbox_ux);
  if(bbox_ly > bbox_uy) std::swap(bbox_ly, bbox_uy);

  auto& net_rtree = rtreeN_.at(layer);
  BgBox metal_bbox(BgPoint(bbox_lx, bbox_ly), BgPoint(bbox_ux, bbox_uy));
  net_rtree.insert({metal_bbox, net});
  
  TrackQuery queries;
  auto& rtree_for_layer = rtreeT_.at(layer);
  rtree_for_layer.query(bgi::intersects(metal_bbox), back_inserter(queries));

  for(const auto& [boost_seg, track_seg] : queries)
  {
    //printf("TrackSegs to remove -> Layer : %d (%d, %d) - (%d, %d) Pointer : %p\n",
    //    track_seg->getLayerIndex(), 
    //    track_seg->getX1(), track_seg->getY1(),
    //    track_seg->getX2(), track_seg->getY2(), track_seg.get());
    deleteTrackSegment(bbox_lx, bbox_ly, bbox_ux, bbox_uy, track_seg);
  }
}

void
RTreeWrapper::insertObstacle(const Obstacle* obs)
{
  int lx = obs->getLx();
  int ly = obs->getLy();
  int ux = obs->getUx();
  int uy = obs->getUy();
  int layer = obs->getLayer()->getIndex();

  if(lx > ux) std::swap(lx, ux);
  if(ly > uy) std::swap(ly, uy);

  auto& obs_rtree = rtreeO_.at(layer);
  const BgBox obs_bbox = obs->getBoostBox();
  obs_rtree.insert({obs_bbox, obs});

  TrackQuery queries;
  auto& track_rtree_for_layer = rtreeT_.at(layer);
  track_rtree_for_layer.query(bgi::intersects(obs_bbox), back_inserter(queries));

  for(const auto& [boost_seg, track_seg] : queries)
    deleteTrackSegment(lx, ly, ux, uy, track_seg);
}

void
RTreeWrapper::insertTrack(const Track* track)
{
  const int track_lx = track->getLx();
  const int track_ly = track->getLy();
  const int track_ux = track->getUx();
  const int track_uy = track->getUy();
  const int layer = track->getLayer()->getIndex();

  auto& rtree_for_layer = rtreeT_.at(layer);

  if(track_lx == track_ux && track_ly == track_uy) 
    return;
  else
  {
    BgSegment boost_seg(BgPoint(track_lx, track_ly), BgPoint(track_ux, track_uy));

    TrackSegmentPtr new_track_seg 
      = std::make_shared<TrackSegment>(boost_seg, track);

    Interval new_interval(track);
    new_interval.segments.push_back({boost_seg, new_track_seg});
    new_interval.non_blank += (track_lx == track_ux) 
                            ? BgInterval::closed(track_ly, track_uy)
                            : BgInterval::closed(track_lx, track_ux);

    track2interval_[track] = new_interval;

    rtree_for_layer.insert({boost_seg, new_track_seg});
  }
}

void
RTreeWrapper::deleteTrackSegment(int x1, int y1, int x2, int y2, TrackSegmentPtr track_seg)
{
  const Track* track = track_seg->getTrack();
  Interval* interval = getTrackInterval(track);
  const int layer = track_seg->getLayerIndex();
  const int offset = track->getOffset();

  auto& segments = interval->segments;

  auto& rtree_for_layer = rtreeT_.at(layer);
  for(auto& [boost_seg, track_seg] : segments)
  {
    //printf("Remove BoostSegment -- Layer : %d (%d, %d) - (%d, %d) Pointer : %p\n", 
    //    track_seg->getLayerIndex(),
    //    int(bg::get<0, 0>(boost_seg)), int(bg::get<0, 1>(boost_seg)),
    //    int(bg::get<1, 0>(boost_seg)), int(bg::get<1, 1>(boost_seg)), track_seg.get());
    auto remove_success = rtree_for_layer.remove({boost_seg, track_seg});
    assert(remove_success == true);
  }

  segments.clear();

  assert(x1 <= x2);
  assert(y1 <= y2);

  bool is_vertical = track->isVertical();
  interval->non_blank -= is_vertical ? BgInterval::open(y1, y2) 
                                     : BgInterval::open(x1, x2);

  auto itr = interval->non_blank.begin();
  while(itr != interval->non_blank.end())
  {
    BgSegment boost_seg 
      = is_vertical ? BgSegment(BgPoint(offset, itr->lower()), BgPoint(offset, itr->upper()))
                    : BgSegment(BgPoint(itr->lower(), offset), BgPoint(itr->upper(), offset));

    int seg_x1 = bg::get<0, 0>(boost_seg);
    int seg_y1 = bg::get<0, 1>(boost_seg);
    int seg_x2 = bg::get<1, 0>(boost_seg);
    int seg_y2 = bg::get<1, 1>(boost_seg);

    TrackSegmentPtr new_track_seg 
      = std::make_shared<TrackSegment>(boost_seg, track);

    // To avoid zero length track segment
    if(seg_x1 != seg_x2 || seg_y1 != seg_y2)
    {
      //printf("Make New TrackSegment Layer : %d (%d, %d) - (%d, %d) Pointer : %p\n", 
      //    layer, seg_x1, seg_y1, seg_x2, seg_y2, new_track_seg.get());
      rtree_for_layer.insert({boost_seg, new_track_seg});
      segments.push_back({boost_seg, new_track_seg});
    }

    itr++;
  }
}

std::set<TrackSegmentPtr>
RTreeWrapper::findTrackSegmentOverlapPin(const Pin* pin) const
{
  int width = pin->getNet()->getBus()->getLayerWidth(pin->getLayer()->getIndex());
  int layer = pin->getLayer()->getIndex();

  int width_h = pin->isVertical() ? width / 2 : 0;
  int width_v = pin->isVertical() ? 0 : width / 2;

  BgBox pin_bbox(BgPoint(pin->getLx() - width_h, pin->getLy() - width_v), 
                 BgPoint(pin->getUx() + width_h, pin->getUy() + width_v));

  int bbox_lx_ext = bg::get<0, 0>(pin_bbox);
  int bbox_ly_ext = bg::get<0, 1>(pin_bbox);
  int bbox_ux_ext = bg::get<1, 0>(pin_bbox);
  int bbox_uy_ext = bg::get<1, 1>(pin_bbox);
  //printf("Ext Pin BBox : (%d, %d) - (%d, %d)\n", bbox_lx_ext, bbox_ly_ext, bbox_ux_ext, bbox_uy_ext);

  TrackQuery queries;
  auto& rtree_for_layer = rtreeT_.at(layer);
  rtree_for_layer.query(bgi::intersects(pin_bbox), back_inserter(queries));

  std::set<TrackSegmentPtr> track_segs;
  for(const auto& [boost_seg, track_seg] : queries)
  {
    int seg_x1 = bg::get<0, 0>(boost_seg);
    int seg_y1 = bg::get<0, 1>(boost_seg);
    int seg_x2 = bg::get<1, 0>(boost_seg);
    int seg_y2 = bg::get<1, 1>(boost_seg);
    //printf("Overlap TrackSegment -- Layer : %d (%d, %d) - (%d, %d)\n", track_seg->getLayerIndex(), seg_x1, seg_y1, seg_x2, seg_y2);
    track_segs.insert(track_seg);
  }

  return track_segs;
}

std::vector<TrackSegmentPtr>
RTreeWrapper::findTrackSegmentIntersect(int target_layer, const BgSegment& target_seg) const
{
  TrackQuery queries;
  rtreeT_[target_layer].query(bgi::intersects(target_seg), back_inserter(queries));

  std::vector<TrackSegmentPtr> track_segs;
  for(const auto& [boost_seg, track_seg] : queries)
    track_segs.push_back(track_seg);

  return track_segs;
}

const Track*
RTreeWrapper::findTrackOverlap(const Pin* pin) const
{
  int layer = pin->getLayerIndex();
  BgBox pin_bbox(BgPoint(pin->getLx(), pin->getLy()), 
                 BgPoint(pin->getUx(), pin->getUy()));

  TrackQuery queries;
  rtreeT_[layer].query(bgi::intersects(pin_bbox), back_inserter(queries));

  const Track* pin_track = nullptr;

  if(queries.size() == 1)
    pin_track = queries.back().second->getTrack();
  else 
  {
//    for(const auto& [boost_seg, track_seg] : queries)
//    {
//      const Track* track = track_seg->getTrack();
//      if(!track_seg->isVertical())
//      {
//        if(track->getUy() == pin->getCy())
//        {
//          pin_track = track;
//          break;
//        }
//      }
//      else if(track_seg->isVertical())
//      {
//        if(track->getUx() == pin->getCx())
//        {
//          pin_track = track;
//          break;
//        }
//      }
//    }
    int cur_width = pin->getNet()->getBus()->getLayerWidth(layer);

    constexpr int k_infinity = std::numeric_limits<int>::max();

		std::pair<BgSegment, TrackSegmentPtr> min_pair = 
      *std::min_element(queries.begin(), queries.end(),
      [&] (std::pair<BgSegment, TrackSegmentPtr> e1, std::pair<BgSegment, TrackSegmentPtr> e2)
      {
        int pin_offset = pin->isVertical() ? pin->getCx() : pin->getCy();
        int dist1 = std::abs(e1.second->getOffset() - pin_offset);
        int dist2 = std::abs(e2.second->getOffset() - pin_offset);

				if(cur_width > e1.second->getTrackWidth()) dist1 = k_infinity;
				if(cur_width > e2.second->getTrackWidth()) dist2 = k_infinity;

        return dist1 < dist2;
      });

    pin_track = min_pair.second->getTrack();
  }
  
  assert(pin_track != nullptr);
  return pin_track;
}

std::vector<const Track*>
RTreeWrapper::findTracksIntersect(int target_layer, const Track* track) const
{
  BgSegment boost_seg(BgPoint(track->getLx(), track->getLy()), 
                      BgPoint(track->getUx(), track->getUy()));

  TrackQuery queries;
  rtreeT_[target_layer].query(bgi::intersects(boost_seg), back_inserter(queries));

  std::set<const Track*> track_set;
  for(const auto& [boost_seg_query, track_seg] : queries)
    track_set.insert(track_seg->getTrack());

  std::vector<const Track*> track_vector;
  for(auto track : track_set)
    track_vector.push_back(track);

  return track_vector;
}

std::vector<const Track*>
RTreeWrapper::findTracksInRegion(int layer, int lx, int ly, int ux, int uy) const
{
  if(lx > ux) std::swap(lx, ux);
  if(ly > uy) std::swap(ly, uy);

  BgBox boost_box(BgPoint(lx, ly), BgPoint(ux, uy));

  TrackQuery queries;
  rtreeT_[layer].query(bgi::intersects(boost_box), back_inserter(queries));

  std::set<const Track*> track_set;
  for(const auto& [boost_seg_query, track_seg] : queries)
    track_set.insert(track_seg->getTrack());

  std::vector<const Track*> track_vector;
  for(auto track : track_set)
    track_vector.push_back(track);

  return track_vector;
}

bool
RTreeWrapper::checkCollisionWithObstacle(int layer, 
                                         int x1, int y1, 
                                         int x2, int y2, 
                                         int width, int spacing) const
{
  const auto queries = this->getIntersectObstacles(layer, x1, y1, x2, y2, width, spacing);
  return queries.size() > 0;
}

ObstacleQuery
RTreeWrapper::getIntersectObstacles(int layer, 
                                    int x1, int y1, 
                                    int x2, int y2, 
                                    int width, int spacing) const
{
  if(x1 > x2) std::swap(x1, x2);
  if(y1 > y2) std::swap(y1, y2);

  // TODO : Fix this stupid code
  width -= 1; 
  int bbox_lx = (x1 == x2) ? x1 - width / 2 : x1;
  int bbox_ly = (x1 == x2) ? y1 : y1 - width / 2;
  int bbox_ux = (x1 == x2) ? x2 + width / 2 : x2;
  int bbox_uy = (x1 == x2) ? y2 : y2 + width / 2;

  bbox_lx -= spacing;
  bbox_ly -= spacing;
  bbox_ux += spacing;
  bbox_uy += spacing;

  BgBox bbox(BgPoint(bbox_lx, bbox_ly), BgPoint(bbox_ux, bbox_uy));

  ObstacleQuery queries;
  rtreeO_[layer].query(bgi::intersects(bbox), back_inserter(queries));

  return queries;
}

Interval* 
RTreeWrapper::getTrackInterval(const Track* track) 
{ 
  return &track2interval_.at(track); 
}

std::vector<Net*>
RTreeWrapper::findNetsInRegion(int layer, int lx, int ly, int ux, int uy) const
{
  if(lx > ux) std::swap(lx, ux);
  if(ly > uy) std::swap(ly, uy);

  BgBox boost_box(BgPoint(lx, ly), BgPoint(ux, uy));

  NetQuery queries;
  rtreeN_[layer].query(bgi::intersects(boost_box), back_inserter(queries));

  std::set<Net*> net_set;
  for(const auto& [boost_seg_query, net] : queries)
    net_set.insert(net);

  std::vector<Net*> net_vector;
  for(auto net : net_set)
    net_vector.push_back(net);

  return net_vector;
}

bool
RTreeWrapper::checkSpacingRule(Net* target_net, 
                               int layer, 
                               int x1, int y1, 
                               int x2, int y2, 
                               int width, int spacing) const
{
  if(x1 > x2) std::swap(x1, x2);
  if(y1 > y2) std::swap(y1, y2);

  // TODO : Fix this stupid code
  width -= 1; 
  int bbox_lx = (x1 == x2) ? x1 - width / 2 : x1;
  int bbox_ly = (x1 == x2) ? y1 : y1 - width / 2;
  int bbox_ux = (x1 == x2) ? x2 + width / 2 : x2;
  int bbox_uy = (x1 == x2) ? y2 : y2 + width / 2;

  bbox_lx -= spacing;
  bbox_ly -= spacing;
  bbox_ux += spacing;
  bbox_uy += spacing;

  // printf("wire_box (%d, %d) - (%d, %d)\n", bbox_lx, bbox_ly, bbox_ux, bbox_uy);
  BgBox wire_box(BgPoint(bbox_lx, bbox_ly), BgPoint(bbox_ux, bbox_uy));

  NetQuery net_query;
  auto& net_rtree = rtreeN_.at(layer);
  net_rtree.query(bgi::intersects(wire_box), back_inserter(net_query));
  // bgi::intersects makes minimum distance as a violation.

  bool violation_net = false;
  for(const auto& [box, net] : net_query)
  {
    if(target_net == net)
      continue;
    violation_net = true;
    break;
  }

//  bool violation_obs = false;
//  ObstacleQuery obs_query;
//  rtreeO_[layer].query(bgi::overlaps(wire_box), back_inserter(obs_query));
//
//  if(obs_query.size() > 0)
//    violation_obs = true;

  return violation_net;
 // return violation_obs || violation_net;
}

}
