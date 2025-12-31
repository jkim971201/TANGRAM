#include "Router.h"
#include "Ilp.h"
#include "RTree.h"
#include "Geometry.h"
#include "BoostGeometry.h"
#include "Util.h"

#include <cstdio>
#include <cassert>
#include <list>
#include <unordered_map>

namespace busroute
{

void
Router::compressIlpResult(std::unordered_map<Bus*, IlpCandidate*>& bus2solution)
{
  printf("Compress Start\n");

  assert(!bus2solution.empty());

  std::vector<IlpCandidate*> solutions;
  const Layer* ctrack_layer = design_name_ == "final_1" ? id2layer_[0] : id2layer_[1]; // m10 => 1
  int ctrack_layer_idx = ctrack_layer->getIndex();

  int width = 0;
  int num_nets = 0;
  for(auto& [bus, sol] : bus2solution)
  {
    num_nets += bus->getNumNet();
    width = bus->getLayerWidth(ctrack_layer_idx);
    solutions.push_back(sol);
  }

  std::vector<const Track*> ctracks = layer2TrackVector_[ctrack_layer];
  std::sort(ctracks.begin(), ctracks.end(), 
    [] (const Track* t1, const Track* t2) { return t1->getOffset() > t2->getOffset(); });

  std::vector<const Track*> tracks_find;

  int spacing = ctrack_layer->getSpacing();
  for(const auto track : ctracks)
  {
    assert(track->isVertical());
    // NOTE : Fix this magic number
    int max_track_offset 
      = (design_name_ == "final_1") ? 2008800 : last_track_offset_; // beta_3, beta_4
    int offset = track->getOffset();
    if(offset > max_track_offset)
      continue;

    if(width > track->getWidth())
      continue;

    int prev_offset = tracks_find.empty() ? max_track_offset : tracks_find.back()->getOffset();
    if(std::abs(offset - prev_offset) < spacing + width)
      continue;
 
    if(track->getUy() != dieUy_)
      continue;

    int track_x_min = track->getLx();
    int track_y_min = track->getLy();
    int track_x_max = track->getUx();
    int track_y_max = track->getUy();

    bool overlap_with_obstacle 
      = global_rtree_->checkCollisionWithObstacle(ctrack_layer_idx, 
                                                  track_x_min,
                                                  track_y_min,
                                                  track_x_max,
                                                  track_y_max,
                                                  width,
                                                  spacing);

    if(overlap_with_obstacle == true)
      continue;

    tracks_find.push_back(track);
    last_track_offset_ = offset;

    if(static_cast<int>(tracks_find.size()) == num_nets)
      break;
  }

  printf("Tracks find : %ld, num_nets : %d\n", tracks_find.size(), num_nets);

  assert(tracks_find.size() == num_nets);

  // Assign bus which has many nets first (to reduce wirelength overhead)
  std::sort(solutions.begin(), solutions.end(),
            [] (IlpCandidate* c1, IlpCandidate* c2) 
            { return c1->getBus()->getNumNet() < c2->getBus()->getNumNet(); } );

  int track_iter = 0;
  for(auto sol : solutions)
  {
    std::list<const Track*> new_list;
    std::vector<const Track*> new_tracks;
    int num_net_this_bus = sol->getBus()->getNumNet();
    for(int i = 0; i < num_net_this_bus; i++)
    {
      new_tracks.push_back(tracks_find[track_iter]);
      track_iter++;
    }
    
    std::sort(new_tracks.begin(), new_tracks.end(), 
      [] (const Track* t1, const Track* t2) { return t1->getOffset() > t2->getOffset(); } );
     
    for(auto new_track : new_tracks)
      new_list.push_back(new_track);

    sol->setZTracks(new_list);
  }
}

void
Router::compressIlpResultPacking(std::unordered_map<Bus*, IlpCandidate*>& bus2solution)
{
  RTree<BgBox, IlpCandidate*> rtree_polygons; // just check for ztrack layer

  std::vector<IlpCandidate*> solutions;
  for(auto& [bus, sol] : bus2solution)
    solutions.push_back(sol);

  // 1. Sort solutions in the order of proximity to center-y of die 
  const int die_cy = (dieUy_ + dieLy_) / 2;
  std::sort(solutions.begin(), solutions.end(),
    [&] (const IlpCandidate* a, const IlpCandidate* b)
    { 
      const auto& a_ztracks = a->getZTracks();
      int a_min = a_ztracks.front()->getOffset();
      int a_max = a_ztracks.back()->getOffset();
      int a_offset = (a_min + a_max) / 2;

      const auto& b_ztracks = b->getZTracks();
      int b_min = b_ztracks.front()->getOffset();
      int b_max = b_ztracks.back()->getOffset();
      int b_offset = (b_min + b_max) / 2;

      return std::abs(a_offset - die_cy) < std::abs(b_offset - die_cy);
    });

  // 2. Insert solutions to RTree (only for ztrack layer)
  std::unordered_map<IlpCandidate*, BgBox> candidate2poly_bbox;
  for(auto& solution : solutions)
  {
    printf("Bus Name : %-5s\n", solution->getBus()->getNameStr().c_str());
    int zshape_layer = solution->getZTracks().front()->getLayerIndex();
    for(auto& poly : solution->getPolygons())
    {
      if(poly.layer != zshape_layer)
        continue;

      auto bbox_poly = makeBoxFromPolygon(poly.polygon);
      rtree_polygons.insert({bbox_poly, solution});

      candidate2poly_bbox[solution] = bbox_poly;
    }
  }

  // 3. Move vertical as possible
  int try_iter = 0;
  const int max_try_iter = 10;
  while(try_iter < max_try_iter)
  {
    int sum_gain_this_iter = 0;
    for(auto& solution : solutions)
    {
      const auto& ztracks = solution->getZTracks();
      int track_min = ztracks.front()->getOffset();
      int track_max = ztracks.back()->getOffset();
      int polygon_cy = (track_min + track_max) / 2;
  
      bool should_go_up = polygon_cy < die_cy ? true : false;
  
      BgBox ztrack_polygon_bbox = candidate2poly_bbox[solution];
      auto [nearest_poly_bbox, nearest_solution] 
        = findIlpCandidatesNear(solution, ztrack_polygon_bbox, rtree_polygons, should_go_up);
  
      if(nearest_solution == nullptr)
        continue;
  
      printf("Bus Name : %-5s\n", solution->getBus()->getNameStr().c_str());
      if(should_go_up == true)
        printf("  Bus (↑) : %-5s\n", nearest_solution->getBus()->getNameStr().c_str());
      else
        printf("  Bus (↓) : %-5s\n", nearest_solution->getBus()->getNameStr().c_str());
  
      int original_cost = std::abs(polygon_cy - die_cy);
      int gain = 
        moveVerticalAsPossible(
          original_cost, 
          should_go_up, 
          ztrack_polygon_bbox, 
          solution, 
          nearest_solution, 
          rtree_polygons,
          candidate2poly_bbox);

      sum_gain_this_iter += gain;
    }

    if(sum_gain_this_iter == 0)
      break;

    try_iter++;
  }
}

std::pair<BgBox, IlpCandidate*>
Router::findIlpCandidatesNear(
  const IlpCandidate* target_solution,
  const BgBox& zshape_polygon_bbox,
  RTree<BgBox, IlpCandidate*>& rtree_polygons,
  bool upper_direction) const
{
  const int box_lx = bg::get<0, 0>(zshape_polygon_bbox);
  const int box_ly = bg::get<0, 1>(zshape_polygon_bbox);
  const int box_ux = bg::get<1, 0>(zshape_polygon_bbox);
  const int box_uy = bg::get<1, 1>(zshape_polygon_bbox);

  std::vector<std::pair<BgBox, IlpCandidate*>> query_vector;
    
  BgBox bbox_for_query 
    = upper_direction == true ? BgBox(BgPoint(box_lx, box_ly), BgPoint(box_ux, dieUy_))
                              : BgBox(BgPoint(box_lx, dieLy_), BgPoint(box_ux, box_uy));

  rtree_polygons.query(bgi::intersects(bbox_for_query), back_inserter(query_vector));

  for(auto itr = query_vector.begin(); itr != query_vector.end();)
  {
    auto [poly_bbox, ilp_candidate] = *itr;
    if(ilp_candidate == target_solution)
      itr = query_vector.erase(itr);
    else
    {
//      int target_layer = target_solution->getZTracks().front()->getLayerIndex();
//      BgPolygon bg_polygon = ilp_candidate->getBgPolygon(target_layer).front();
//      BgPolygon query_polygon = makePolygonFromBox(bbox_for_query);
//      if(bg::intersects(bg_polygon, query_polygon) == false)
//        itr = query_vector.erase(itr);
//      else
        itr++;
    }
  }

  if(query_vector.empty() == true)
  {
    BgBox empty_bbox;
    return {empty_bbox, nullptr};
  }

  std::sort(query_vector.begin(), query_vector.end(),
  [&] (std::pair<BgBox, IlpCandidate*>& p1, std::pair<BgBox, IlpCandidate*>& p2)
  { 
    if(upper_direction == true) // Compare with Ly of BgBox
      return bg::get<0, 1>(p1.first) < bg::get<0, 1>(p2.first);
    else // Compare with Uy of BgBox
      return bg::get<1, 1>(p1.first) > bg::get<1, 1>(p2.first); 
  }); 
  return query_vector.front();
}

int
Router::moveVerticalAsPossible(
  int original_cost,
  bool move_higher,
  const BgBox& old_box,
  IlpCandidate* target_candidate,
  IlpCandidate* closest_candidate,
  RTree<BgBox, IlpCandidate*>& rtree_polygons,
  std::unordered_map<IlpCandidate*, BgBox>& candidate2poly_bbox)
{
  Bus* target_bus = target_candidate->getBus();

  const int num_bit = static_cast<int>(target_bus->getNumNet());
  const Track* min_track_closest_candidate = closest_candidate->getZTracks().front();
  const Track* max_track_closest_candidate = closest_candidate->getZTracks().back();
  const int min_offset_closest_candidate = min_track_closest_candidate->getOffset();
  const int max_offset_closest_candidate = max_track_closest_candidate->getOffset();
  assert(min_offset_closest_candidate < max_offset_closest_candidate);

  const int track_min = target_candidate->getZTracks().front()->getOffset();
  const int track_max = target_candidate->getZTracks().back()->getOffset();

  const int target_layer = min_track_closest_candidate->getLayerIndex();

  const int search_lx = target_bus->getSrcMultiPin()->getLx();
  const int search_ly = move_higher == true ? track_min : max_offset_closest_candidate;
  const int search_ux = target_bus->getSrcMultiPin()->getUx();
  const int search_uy = move_higher == true ? min_offset_closest_candidate : track_max;

  std::vector<const Track*> track_vectors;
  track_vectors 
    = global_rtree_->findTracksInRegion(target_layer,
                                        search_lx,
                                        search_ly,
                                        search_ux,
                                        search_uy);

  // If there are not enough tracks, do nothing.
  if(track_vectors.size() < num_bit)
    return 0;

  std::sort(track_vectors.begin(), track_vectors.end(),
    [&] (const Track* t1, const Track* t2)
    { 
      if(move_higher == true)
        return t1->getOffset() > t2->getOffset(); 
      else
        return t1->getOffset() < t2->getOffset(); 
    });
  
  int layer_width = target_bus->getLayerWidth(target_layer);
  int layer_spacing = id2layer_.at(target_layer)->getSpacing();
  const Track* prev_track = move_higher == true ? min_track_closest_candidate : max_track_closest_candidate;

  std::vector<const Track*> new_track_vector;
  std::list<const Track*> new_list;
  for(auto track : track_vectors)
  {
    assert(track->isVertical() == false);
     
    int width_constraint = track->getWidth();
    if(layer_width > width_constraint)
      continue;

    int offset = track->getOffset();
    int prev_offset = prev_track->getOffset();
    if(std::abs(offset - prev_offset) < layer_spacing + layer_width)
      continue;

    new_track_vector.push_back(track);
    prev_track = track;

    if(new_track_vector.size() == num_bit)
      break;
  }

  std::sort(new_track_vector.begin(), new_track_vector.end(), 
    [] (const Track* t1, const Track* t2) { return t1->getOffset() < t2->getOffset(); });

  for(auto track : new_track_vector)
    new_list.push_back(track);

  const int new_track_cy = (new_list.front()->getOffset() + new_list.back()->getOffset()) / 2;
  const int die_cy = (dieUy_ + dieLy_) / 2;
  const int new_cost = std::abs(new_track_cy - die_cy);
  const int expected_gain = original_cost - new_cost;
  if(expected_gain <= 0) // Do nothing if gain is minus
    return 0 ;

  // Remove old bbox from RTree
  int old_box_lx = bg::get<0, 0>(old_box);
  int old_box_ly = bg::get<0, 1>(old_box);
  int old_box_ux = bg::get<1, 0>(old_box);
  int old_box_uy = bg::get<1, 1>(old_box);
  auto remove_success = rtree_polygons.remove({old_box, target_candidate});
  assert(remove_success == true);

  int new_box_lx = old_box_lx;
  int new_box_ly = new_list.front()->getOffset();
  int new_box_ux = old_box_ux;
  int new_box_uy = new_list.back()->getOffset();
  BgBox new_box(BgPoint(new_box_lx, new_box_ly), BgPoint(new_box_ux, new_box_uy));

  candidate2poly_bbox[target_candidate] = new_box;

  rtree_polygons.insert({new_box, target_candidate});

  target_candidate->setZTracks(new_list);

  printf(ANSI_GREEN "Target bus : %-5s Closest bus : %-5s\n" ANSI_RESET, 
    target_bus->getName().data(), 
    closest_candidate->getBus()->getName().data());
  if(move_higher == true)
    printf(ANSI_GREEN "Move %-5s higher as possible\n" ANSI_RESET, target_bus->getName().data());
  else
    printf(ANSI_GREEN "Move %-5s lower  as possible\n" ANSI_RESET, target_bus->getName().data());
  printf("\n");

  return expected_gain;
}

}
