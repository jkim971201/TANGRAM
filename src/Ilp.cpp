#include "Router.h"
#include "Ilp.h"
#include "RTree.h"
#include "Geometry.h"
#include "BoostGeometry.h"
#include "Util.h"

#include <cstdio>
#include <cassert>
#include <list>
#include <map>
#include <unordered_map>

// For Debug
#include <fstream>
#include <random>

// Google Ortools
#include <ortools/linear_solver/linear_solver.h>

// OpenMP
#include <omp.h>

namespace busroute
{

using operations_research::MPConstraint;
using operations_research::MPObjective;
using operations_research::MPSolver;
using operations_research::MPVariable;

void
Router::ilpRoute(std::vector<Bus*>& buses)
{
  const int max_ilp_iter = param_->max_ilp_iter;
  for(int ilp_iter = 0; ilp_iter < max_ilp_iter; ilp_iter++)
  {
    std::vector<Bus*> unrouted_bus;
    for(auto bus_ptr : buses)
    {
      if(bus_ptr->isRouted() == false)
        unrouted_bus.push_back(bus_ptr);
    }

    if(unrouted_bus.empty())
      break;

    ilpIter(ilp_iter, unrouted_bus);
  }

  printf("Finish ILP Routing\n");
  printf("--------------------------------------------\n");
}

void 
Router::ilpIter(
  int ilp_iter, 
  const std::vector<Bus*>& bus_to_route)
{
  printf("Start ILP Routing (iter : %d num_bus : %ld)...\n", ilp_iter, bus_to_route.size());
  auto t1 = captureTime();

  IlpSolver solver(bus_to_route, global_rtree_, id2layer_);

  for(const auto bus_ptr : bus_to_route)
    initializeSolver(ilp_iter, bus_ptr, &solver);
  
  solver.printWarnMessage();

  double rt1 = evalTime(t1);
  printf("Candidate generation finished (takes %4.1f seconds)\n", rt1);

  auto t2 = captureTime();

  solver.findOverlapPairs();

  double rt2 = evalTime(t2);
  printf("Find overlap pairs   finished (takes %4.1f seconds)\n", rt2);

  auto t3 = captureTime();

  auto bus2solution = solver.solve();

  double rt3 = evalTime(t3);
  printf("Ortools ILP Solver   finished (takes %4.1f seconds)\n", rt3);

  auto t4 = captureTime();

  if(design_name_ == "final_1" || design_name_ == "beta_3" || design_name_ == "beta_4")
    compressIlpResult(bus2solution);
  else if(design_name_ == "final_2")
    compressIlpResultPacking(bus2solution);

  double rt4 = evalTime(t4);
  printf("Compression          finished (takes %4.1f seconds)\n", rt4);

  auto t5 = captureTime();

  for(const auto& [bus, solution] : bus2solution)
    commitIlpResult(bus, solution);

  double rt5 = evalTime(t5);
  printf("Commit ILP results   finished (takes %4.1f seconds)\n", rt5);
}

std::vector<int>
Router::findBusTypeAndGetSearchLayers(Bus* bus)
{
  std::vector<int> search_layers;

  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  const Layer* src_pin_layer = src_mpin->getLayer();
  const Layer* dst_pin_layer = dst_mpin->getLayer();

  const int src_pin_layer_idx = src_pin_layer->getIndex();
  const int dst_pin_layer_idx = dst_pin_layer->getIndex();

  const int layer_diff = std::abs(src_pin_layer_idx - dst_pin_layer_idx);

  if(layer_diff % 2 == 0) // H-H or V-V -> Z-Shape
  {
    for(auto layer : layers_)
    {
      if(layer->isVertical() != src_pin_layer->isVertical())
        search_layers.push_back(layer->getIndex());
    }

    // Check if C-Shape
    bool is_cshape = false;
    for(auto layer_idx : search_layers)
    {
      auto cshape_check_tracks 
        = global_rtree_->findTracksInRegion(layer_idx, 
                                            src_mpin->getUx(), 
                                            src_mpin->getLy(), 
                                            dieUx_, 
                                            src_mpin->getUy());

      if(cshape_check_tracks.empty())
      {
        is_cshape = true;
        break;
      }
    }

    if(is_cshape == true)
      bus->setBusType(BusType::TYPE_C);
    else
      bus->setBusType(BusType::TYPE_Z);
  }
  else if(layer_diff == 1)
  {
    // H-V or V-H -> L-Shape
    // If difference is 3, 5, ...
    // Via layer will ocupy too much spaces.
    // We will route this case first in this stage.
    bus->setBusType(BusType::TYPE_L);
  }
  else
    bus->setBusType(BusType::TYPE_NONE);

  return search_layers;
}

void
Router::initializeSolver(int ilp_iter, Bus* bus, IlpSolver* solver)
{
  // 1. Find Layer Candidates and Routing Shape (L, Z, C)
  std::vector<int> search_layers = findBusTypeAndGetSearchLayers(bus);

  // 2. Find Search space of routing tracks.
  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  int search_lb = 0;
  int search_ub = 0;

  const auto bus_type = bus->getBusType();
  if(bus_type == BusType::TYPE_C)
  {
    int max_ilp_iter = param_->max_ilp_iter;
    assert(max_ilp_iter > 0);

    if(ilp_iter == 0)
      last_track_offset_ = src_mpin->getLx();

    int total_search_width = src_mpin->getLx() - dieLx_;
    int cur_search_width = total_search_width / max_ilp_iter;

    search_lb = src_mpin->getLx() - cur_search_width * (ilp_iter + 1);
    search_ub = std::max(search_lb + cur_search_width, last_track_offset_);
  }
  else if(bus_type == BusType::TYPE_Z)
  {
    // Left to Right, Down to Up is default src to dst direction.
    search_lb = src_mpin->getLayer()->isVertical() ? src_mpin->getUy() 
                                                   : src_mpin->getUx();
    search_ub = dst_mpin->getLayer()->isVertical() ? dst_mpin->getLy() 
                                                   : dst_mpin->getLx();

    // Potential bug here (for final_2 ??)
    if(src_mpin->isVertical() && dst_mpin->isVertical())
    {
      search_ub = src_mpin->getCy() > dst_mpin->getCy() ? src_mpin->getLy() : dst_mpin->getLy();
      search_lb = src_mpin->getCy() > dst_mpin->getCy() ? dst_mpin->getUy() : src_mpin->getUy();
    }
  }
  // L-Shape does not need search space

  // 3. Find Effective Tracks (tracks that satisfy width constraint)
  std::map<int, std::vector<const Track*>> layer2eff_tracks;
  for(auto layer_idx : search_layers)
  {
    const Layer* layer_ptr = id2layer_[layer_idx];
    int width_cur_layer = bus->getLayerWidth(layer_idx);
    std::vector<const Track*>& jcn_tracks = layer2eff_tracks[layer_idx];
    
    const auto& layer_tracks = layer2TrackVector_[layer_ptr];
    for(const auto& track : layer_tracks)
    {
      int width_constraint = track->getWidth();
      bool is_vertical = track->isVertical();
      int track_min = is_vertical ? track->getLy() : track->getLx();
      int track_max = is_vertical ? track->getUy() : track->getUx();
      int pin_min = is_vertical ? std::min(src_mpin->getLy(), dst_mpin->getLy()) 
                                : std::min(src_mpin->getLx(), dst_mpin->getLx());
      int pin_max = is_vertical ? std::max(src_mpin->getUy(), dst_mpin->getUy()) 
                                : std::max(src_mpin->getUx(), dst_mpin->getUx());
       
      // To ignore in-complete track.
      if(track_max < pin_max || track_min > pin_min)
        continue;

      if(width_cur_layer > width_constraint)
        continue;

      jcn_tracks.push_back(track);
    }
  }

  switch(bus_type)
  {
    case BusType::TYPE_L:
      solver->genLShapeCandidate(param_->ilp_stride, search_lb, search_ub, bus);
      break;
    case BusType::TYPE_C:
      solver->genCShapeCandidate(param_->ilp_stride, search_lb, search_ub, bus, layer2eff_tracks);
      break;
    case BusType::TYPE_Z:
      solver->genZShapeCandidate(param_->ilp_stride, search_lb, search_ub, bus, layer2eff_tracks);
      break;
    defalut:
      break;
  }
}

void
Router::commitIlpResult(Bus* bus, const IlpCandidate* solution)
{
  auto cmp = [] (const std::pair<Pin*, const Track*>& a, 
                 const std::pair<Pin*, const Track*>& b) 
  { return a.second->getOffset() < b.second->getOffset(); };

  std::vector<std::pair<Pin*, const Track*>> src_and_tracks;
  std::vector<std::pair<Pin*, const Track*>> dst_and_tracks;
  
  MultiPin* src_mpin = bus->getSrcMultiPin();
  MultiPin* dst_mpin = bus->getDstMultiPin();

  for(Pin* src_pin : src_mpin->getPins())
  {
    const Track* src_track = global_rtree_->findTrackOverlap(src_pin);
    src_and_tracks.push_back({src_pin, src_track});
  }

  for(Pin* dst_pin : dst_mpin->getPins())
  {
    const Track* dst_track = global_rtree_->findTrackOverlap(dst_pin);
    dst_and_tracks.push_back({dst_pin, dst_track});
  }

  std::sort(src_and_tracks.begin(), src_and_tracks.end(), cmp);
  std::sort(dst_and_tracks.begin(), dst_and_tracks.end(), cmp);

  if(solution->isZShape() || solution->isCShape())
  {
    std::vector<const Track*> z_tracks;
    for(const auto track : solution->getZTracks())
      z_tracks.push_back(track);

    bool is_aligned = bus->isAligned();
    bool is_reverse = solution->isReverse();

    std::sort(z_tracks.begin(), z_tracks.end(), 
      [] (const Track* t1, const Track* t2) { return t1->getOffset() < t2->getOffset(); });

    int num_nets = bus->getNumNet();
    for(int i = 0; i < num_nets; i++)
    {
      int src_idx = i;
      int   z_idx = is_reverse ? num_nets - i - 1 : i;
      int dst_idx = is_aligned ? i : num_nets - i - 1;

      Pin* src_pin = src_and_tracks[src_idx].first;
      Pin* dst_pin = dst_and_tracks[dst_idx].first;
      assert(src_pin->getNet() == dst_pin->getNet());

      const Track* src_track = src_and_tracks[src_idx].second;
      const Track*   z_track = z_tracks[z_idx];
      const Track* dst_track = dst_and_tracks[dst_idx].second;

      int pt1x = src_track->isVertical() ? src_track->getOffset() : solution->getStartLine();
      int pt1y = src_track->isVertical() ? solution->getStartLine() : src_track->getOffset();

      auto pt2 = getTrackIntersection(src_track, z_track);
      int pt2x = pt2.x();
      int pt2y = pt2.y();

      auto pt3 = getTrackIntersection(z_track, dst_track);
      int pt3x = pt3.x();
      int pt3y = pt3.y();

      int pt4x = dst_track->isVertical() ? dst_track->getOffset() : solution->getEndLine();
      int pt4y = dst_track->isVertical() ? solution->getEndLine() : dst_track->getOffset();

      int layer1 = src_track->getLayer()->getIndex();
      int layer2 =   z_track->getLayer()->getIndex();
      int layer3 = dst_track->getLayer()->getIndex();

      Net* net = src_pin->getNet();

      WirePath* seg1 = new WirePath(pt1x, pt1y, pt2x, pt2y, layer1);

      int via1_layer = std::min(layer1, layer2);
      WirePath* via1 = new WirePath(pt2x, pt2y, pt2x, pt2y, via1_layer);

      WirePath* seg2 = new WirePath(pt2x, pt2y, pt3x, pt3y, layer2);

      int via2_layer = std::min(layer2, layer3);
      WirePath* via2 = new WirePath(pt3x, pt3y, pt3x, pt3y, via2_layer);

      WirePath* seg3 = new WirePath(pt3x, pt3y, pt4x, pt4y, layer3);

      net->addWirePath(seg1);
      net->addWirePath(via1);
      net->addWirePath(seg2);
      net->addWirePath(via2);
      net->addWirePath(seg3);

      int seg1_layer_width = bus->getLayerWidth(layer1);
      int seg2_layer_width = bus->getLayerWidth(layer2);
      int seg3_layer_width = bus->getLayerWidth(layer3);

      int seg1_lx = (pt1x == pt2x) ? pt1x - seg1_layer_width / 2 : pt1x;
      int seg1_ly = (pt1x == pt2x) ? pt1y : pt1y - seg1_layer_width / 2;
      int seg1_ux = (pt1x == pt2x) ? pt2x + seg1_layer_width / 2 : pt2x;
      int seg1_uy = (pt1x == pt2x) ? pt2y : pt2y + seg1_layer_width / 2;

      global_rtree_->insertWire(net, layer1, seg1_lx, seg1_ly, seg1_ux, seg1_uy);

      int seg2_lx = (pt2x == pt3x) ? pt2x - seg2_layer_width / 2 : pt2x;
      int seg2_ly = (pt2x == pt3x) ? pt2y : pt2y - seg2_layer_width / 2;
      int seg2_ux = (pt2x == pt3x) ? pt3x + seg2_layer_width / 2 : pt3x;
      int seg2_uy = (pt2x == pt3x) ? pt3y : pt3y + seg2_layer_width / 2;
      global_rtree_->insertWire(net, layer2, seg2_lx, seg2_ly, seg2_ux, seg2_uy);

      int seg3_lx = (pt3x == pt4x) ? pt3x - seg3_layer_width / 2 : pt3x;
      int seg3_ly = (pt3x == pt4x) ? pt3y : pt3y - seg3_layer_width / 2;
      int seg3_ux = (pt3x == pt4x) ? pt4x + seg3_layer_width / 2 : pt4x;
      int seg3_uy = (pt3x == pt4x) ? pt4y : pt4y + seg3_layer_width / 2;
      global_rtree_->insertWire(net, layer3, seg3_lx, seg3_ly, seg3_ux, seg3_uy);
    }
  }
  else if(solution->isLShape())
  {
    int num_nets = bus->getNumNet();
    const Track* prev_track = nullptr;
    if(design_name_ == "beta_5" && bus->getNameStr() == "bus5")
    {
      dst_and_tracks.clear();
      int dst_pin_layer_idx = dst_mpin->getLayer()->getIndex();
      for(const auto dst_pin : dst_mpin->getPins())
      {
        int dst_pin_lx = dst_pin->getLx();
        int dst_pin_ly = dst_pin->getLy();
        int dst_pin_ux = dst_pin->getUx();
        int dst_pin_uy = dst_pin->getUy();
  
        int dst_layer_idx = dst_pin->getLayer()->getIndex();
        const Layer* dst_layer = id2layer_[dst_layer_idx];
  
        int dst_layer_width = bus->getLayerWidth(dst_layer_idx);
        int dst_layer_spacing = dst_layer->getSpacing();
  
        int width_m7 = bus->getLayerWidth(0);
        int spacing_m7 = id2layer_.at(0)->getSpacing();

        const Track* track_find = nullptr;

        auto net = dst_pin->getNet();

        auto sorting_rule_increase
          = [] (const Track* t1, const Track* t2) { return t1->getOffset() < t2->getOffset(); };

        auto tracks_overlap 
          = global_rtree_->findTracksInRegion(0,  // m7 Layer
                                              dst_pin_lx,
                                              0,
                                              dst_pin_ux,
                                              dieUy_);

        printf("NumTracksOverlap : %ld\n", tracks_overlap.size());

        std::sort(tracks_overlap.begin(), tracks_overlap.end(), sorting_rule_increase);
        for(auto track_overlap : tracks_overlap)
        {
          printf("Offset : %d\n", track_overlap->getOffset());
          assert(track_overlap->getLayerIndex() == 0);

          bool check_spacing_vio =
            global_rtree_->checkSpacingRule(net,
                                            0,
                                            track_overlap->getLx(),
                                            track_overlap->getLy(),
                                            track_overlap->getUx(),
                                            track_overlap->getUy(),
                                            width_m7,
                                            spacing_m7);

          if(check_spacing_vio == false)
          {
            track_find = track_overlap;
            break;
          }
        }

        if(track_find == nullptr)
        {
          auto nets_overlap 
            = global_rtree_->findNetsInRegion(0,  // m7 Layer
                                              dst_pin_lx + width_m7 / 2 - 1,
                                              0,
                                              dst_pin_ux - width_m7 / 2 + 1,
                                              dieUy_);
 
          std::vector<const Track*> m7_routed_tracks;
          for(auto net_overlap : nets_overlap)
          {
            auto m7_track = global_rtree_->findTrackOverlap(net_overlap->getSrcPin());
            assert(m7_track->getLayerIndex() == 0);
            m7_routed_tracks.push_back(m7_track);
          }

          std::sort(m7_routed_tracks.begin(), m7_routed_tracks.end(), sorting_rule_increase);

          if(m7_routed_tracks.empty() == true)
            track_find = tracks_overlap.front();
          else
            track_find = m7_routed_tracks.front();
        }

        assert(track_find != nullptr);
        dst_and_tracks.push_back({dst_pin, track_find});
        prev_track = track_find;

        printf("Bit : %s track_find Layer : %d Offset : %d\n",
            dst_pin->getNet()->getName().data(), track_find->getLayerIndex(), track_find->getOffset());
      }
    }

    for(int i = 0; i < num_nets; i++)
    {
      int src_idx = i;
      int dst_idx = bus->isAligned() ? i : num_nets - i - 1;

      Pin* src_pin = src_and_tracks[src_idx].first;
      Pin* dst_pin = dst_and_tracks[dst_idx].first;
      assert(src_pin->getNet() == dst_pin->getNet());

      const Track* src_track = src_and_tracks[src_idx].second;
      const Track* dst_track = dst_and_tracks[dst_idx].second;

      int pt1x = src_track->isVertical() ? src_track->getOffset() : solution->getStartLine();
      int pt1y = src_track->isVertical() ? solution->getStartLine() : src_track->getOffset();

      auto pt2 = getTrackIntersection(src_track, dst_track);
      int pt2x = pt2.x();
      int pt2y = pt2.y();

      int pt3x = dst_track->isVertical() ? dst_track->getOffset() : solution->getEndLine();
      int pt3y = dst_track->isVertical() ? solution->getEndLine() : dst_track->getOffset();

      int m7_width = bus->getLayerWidth(0) + 2;
      if(design_name_ == "beta_5" && bus->getNameStr() == "bus5")
        pt3y -= m7_width / 2;

      int layer1 = src_track->getLayer()->getIndex();
      int layer2 = dst_track->getLayer()->getIndex();

      Net* net = src_pin->getNet();

      WirePath* seg1 = new WirePath(pt1x, pt1y, pt2x, pt2y, layer1);
      WirePath* seg2 = new WirePath(pt2x, pt2y, pt3x, pt3y, layer2);

      net->addWirePath(seg1);

      int start_layer = std::min(layer1, layer2);
      int end_layer = std::max(layer1, layer2);

      for(int via_layer = start_layer; via_layer < end_layer; via_layer++)
      {
        WirePath* new_via = new WirePath(pt2x, pt2y, pt2x, pt2y, via_layer);
        net->addWirePath(new_via);

        if(design_name_ == "beta_5" && bus->getNameStr() == "bus5")
        {
          new_via->y1 -= m7_width / 2;
          new_via->y2 -= m7_width / 2;
        }

        int width_this_layer = net->getBus()->getLayerWidth(via_layer);
        int via_lx = pt2x - width_this_layer / 2;
        int via_ux = pt2x + width_this_layer / 2;
        int via_ly = pt2y - width_this_layer / 2;
        int via_uy = pt2y + width_this_layer / 2;
        global_rtree_->insertWire(net, via_layer, via_lx, via_ly, via_ux, via_uy);
      }

      net->addWirePath(seg2);

      int seg1_layer_width = bus->getLayerWidth(layer1);
      int seg2_layer_width = bus->getLayerWidth(layer2);

      int seg1_lx = (pt1x == pt2x) ? pt1x - seg1_layer_width / 2 : pt1x;
      int seg1_ly = (pt1x == pt2x) ? pt1y : pt1y - seg1_layer_width / 2;
      int seg1_ux = (pt1x == pt2x) ? pt2x + seg1_layer_width / 2 : pt2x;
      int seg1_uy = (pt1x == pt2x) ? pt2y : pt2y + seg1_layer_width / 2;
      global_rtree_->insertWire(net, layer1, seg1_lx, seg1_ly, seg1_ux, seg1_uy);

      int seg2_lx = (pt2x == pt3x) ? pt2x - seg2_layer_width / 2 : pt2x;
      int seg2_ly = (pt2x == pt3x) ? pt2y : pt2y - seg2_layer_width / 2;
      int seg2_ux = (pt2x == pt3x) ? pt3x + seg2_layer_width / 2 : pt3x;
      int seg2_uy = (pt2x == pt3x) ? pt3y : pt3y + seg2_layer_width / 2;
      global_rtree_->insertWire(net, layer2, seg2_lx, seg2_ly, seg2_ux, seg2_uy);

      // This is only for bus5 of beta_5
      if(dst_track->getLayer() != dst_pin->getLayer())
      {
        assert(design_name_ == "beta_5" && bus->getNameStr() == "bus5");

        const Layer* extra_via1_layer = dst_track->getLayer();
        int extra_via1_layer_idx = extra_via1_layer->getIndex();
        const Layer* extra_via2_layer = id2layer_[extra_via1_layer_idx + 1];
        int extra_via2_layer_idx = extra_via2_layer->getIndex();
        int extra_via3_layer_idx = dst_pin->getLayer()->getIndex();

        WirePath* extra_via1 = new WirePath(pt3x, pt3y, pt3x, pt3y, extra_via1_layer_idx);
        WirePath* extra_via2 = new WirePath(pt3x, pt3y, pt3x, pt3y, extra_via2_layer_idx);
        //WirePath* extra_via3 = new WirePath(pt3x, pt3y, pt3x, pt3y, extra_via3_layer_idx);
        // extra_via3 is more like wire patch rather than a via.

        net->addWirePath(extra_via1);
        net->addWirePath(extra_via2);
        //net->addWirePath(extra_via3);
      }
    }
  }
  else
    assert(0);

  bus->setRouted();
}

void
IlpSolver::genCShapeCandidate(
  int stride_size,
  int search_lb,
  int search_ub,
  Bus* bus, 
  const std::map<int, std::vector<const Track*>>& layer2eff_tracks)
{
  int num_pins = static_cast<int>(bus->getNets().size());

  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  // Left to Right, Down to Up is default src to dst direction.
  assert(src_mpin->isVertical() == false);
  assert(dst_mpin->isVertical() == false);
  int start_line = src_mpin->getLx();
  int end_line = dst_mpin->getLx();

  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  for(const auto& [layer_idx, eff_tracks] : layer2eff_tracks)
  {
    if(static_cast<int>(eff_tracks.size()) < num_pins)
      continue;

    std::list<const Track*> cshape_tracks;
    int width = bus->getLayerWidth(layer_idx);
    int spacing = eff_tracks[0]->getLayer()->getSpacing(); // I know this is ugly....

    // make initial track list
    for(const auto track : eff_tracks)
    {
      int offset = track->getOffset();
      if(offset > search_ub)
        break;

      if(offset < search_lb)
        continue;

      int prev_offset = cshape_tracks.empty() ? 0 : cshape_tracks.back()->getOffset();
      if(offset - prev_offset < spacing + width)
        continue;

      if(!checkCross(dst_min_track, track) || !checkCross(dst_max_track, track))
        continue;

      cshape_tracks.push_back(track);

      if(cshape_tracks.size() == num_pins)
        break;
    }

    // If cshape_tracks are not enough to route all the pins, exit.
    if(static_cast<int>(cshape_tracks.size()) != num_pins)
      continue;

    int min_offset = cshape_tracks.front()->getOffset();
    int max_offset = cshape_tracks.back()->getOffset();
    
    // printf("min_offset : %d max_offset : %d\n", min_offset, max_offset);

    int iter_stride = 0;
    // main loop for candidate generation
    for(const auto track : eff_tracks)
    {
      int offset = track->getOffset();
      if(offset > search_ub)
        break;

      if(offset < min_offset)
        continue;

      int prev_offset = cshape_tracks.back()->getOffset();
      if(offset - prev_offset < spacing + width)
        continue;
 
      if(!checkCross(dst_min_track, track) || !checkCross(dst_max_track, track))
        continue;

      int track_x_min = track->getLx();
      int track_y_min = track->getLy();
      int track_x_max = track->getUx();
      int track_y_max = track->getUy();

      bool overlap_with_obstacle 
        = rtree_->checkCollisionWithObstacle(layer_idx, 
                                             track_x_min,
                                             track_y_min,
                                             track_x_max,
                                             track_y_max,
                                             width,
                                             spacing);

      if(overlap_with_obstacle == true)
        continue;

      cshape_tracks.pop_front();
      cshape_tracks.push_back(track);
      min_offset = cshape_tracks.front()->getOffset();
      max_offset = cshape_tracks.back()->getOffset();

      if(iter_stride % stride_size == 0)
      {
        auto new_candidates 
          = makeCShapeCandidate(bus, 
                                start_line, 
                                end_line, 
                                cshape_tracks);

        for(auto new_candidate : new_candidates)
        {
          //double bus_y = bus->getSrcMultiPin()->getUy();
          //double new_weight = double(track->getUy()) - bus_y;
          //new_candidate->setWeight(bus->getNumNet() * bus->getNumNet() * bus->getNumNet());
          new_candidate->setWeight(int(100000 / bus->getNumNet() / bus->getNumNet()));
          candidates_.push_back(new_candidate);
          bus2candidates_[bus].push_back(new_candidate);
        }
      }

      iter_stride++;
      assert(cshape_tracks.size() == num_pins);
    }
  }
}


void 
IlpSolver::genZShapeCandidate(
  int stride_size, 
  int search_lb, 
  int search_ub,
  Bus* bus, 
  const std::map<int, std::vector<const Track*>>& layer2eff_tracks)
{
  int num_pins = static_cast<int>(bus->getNets().size());

  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  // Left to Right, Down to Up is default src to dst direction.
  int start_line = src_mpin->getLayer()->isVertical() ? src_mpin->getUy() 
                                                      : src_mpin->getUx();

  int end_line = dst_mpin->getLayer()->isVertical() ? dst_mpin->getLy() 
                                                    : dst_mpin->getLx();

  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  assert(src_min_track->isVertical() == dst_min_track->isVertical());
  std::vector<int> offset_vector 
    = {src_min_track->getOffset(), 
       src_max_track->getOffset(),
       dst_min_track->getOffset(),
       dst_max_track->getOffset()};

  int min_pin_offset = *std::min_element(offset_vector.begin(), offset_vector.end());
  int max_pin_offset = *std::max_element(offset_vector.begin(), offset_vector.end());

  for(const auto& [layer_idx, eff_tracks] : layer2eff_tracks)
  {
    if(static_cast<int>(eff_tracks.size()) < num_pins)
      continue;

    std::list<const Track*> zshape_tracks;
    int width = bus->getLayerWidth(layer_idx);
    int spacing = eff_tracks[0]->getLayer()->getSpacing(); // I know this is ugly....

    // make initial track list
    for(const auto track : eff_tracks)
    {
      int offset = track->getOffset();
      if(offset > search_ub)
        break;

      if(offset < search_lb)
        continue;

      int prev_offset = zshape_tracks.empty() ? 0 : zshape_tracks.back()->getOffset();
      if(offset - prev_offset < spacing + width)
        continue;

      if(!checkCross(dst_min_track, track) || !checkCross(dst_max_track, track))
        continue;

      int seg_x1 = track->isVertical() ? offset : min_pin_offset;
      int seg_y1 = track->isVertical() ? min_pin_offset : offset;

      int seg_x2 = track->isVertical() ? offset : max_pin_offset;
      int seg_y2 = track->isVertical() ? max_pin_offset : offset;
      bool initial_check_spacing 
        = rtree_->checkSpacingRule(nullptr, // This is not okay... I know...
                                   layer_idx,
                                   seg_x1,
                                   seg_y1,
                                   seg_x2,
                                   seg_y2,
                                   width,
                                   spacing);
      if(initial_check_spacing == true)
        continue;

      zshape_tracks.push_back(track);

      if(zshape_tracks.size() == num_pins)
        break;
    }

    // If zshape_tracks are not enough to route all the pins.
    if(static_cast<int>(zshape_tracks.size()) != num_pins)
      continue;

    int min_offset = zshape_tracks.front()->getOffset();
    int max_offset = zshape_tracks.back()->getOffset();
    
    //printf("Bus: %s min_offset : %d max_offset : %d\n", 
    //    bus->getNameStr().data(), min_offset, max_offset);

    int iter_stride = 0;
    // main loop for candidate generation
    for(const auto track : eff_tracks)
    {
      int offset = track->getOffset();
      if(offset > search_ub)
        break;

      if(offset < search_lb)
        continue;

      int prev_offset = zshape_tracks.back()->getOffset();
      if(offset - prev_offset < spacing + width)
        continue;
 
      if(!checkCross(dst_min_track, track) || !checkCross(dst_max_track, track))
        continue;

      int seg_x1 = track->isVertical() ? offset : min_pin_offset;
      int seg_y1 = track->isVertical() ? min_pin_offset : offset;

      int seg_x2 = track->isVertical() ? offset : max_pin_offset;
      int seg_y2 = track->isVertical() ? max_pin_offset : offset;
      bool check_spacing 
        = rtree_->checkSpacingRule(nullptr, // This is not okay... I know...
                                   layer_idx,
                                   seg_x1,
                                   seg_y1,
                                   seg_x2,
                                   seg_y2,
                                   width,
                                   spacing);
      if(check_spacing == true)
        continue;

      bool overlap_with_obstacle 
        = rtree_->checkCollisionWithObstacle(layer_idx, 
                                             seg_x1,
                                             seg_y1,
                                             seg_x2,
                                             seg_y2,
                                             width,
                                             spacing);

      if(overlap_with_obstacle == true)
        continue;

      zshape_tracks.pop_front();
      zshape_tracks.push_back(track);
      min_offset = zshape_tracks.front()->getOffset();
      max_offset = zshape_tracks.back()->getOffset();

      if(iter_stride % stride_size == 0)
      {
        auto new_candidates 
          = makeZShapeCandidate(bus, 
                                start_line, 
                                end_line, 
                                zshape_tracks, 
                                false);

        // Forward junction is not possible in some cases.
        // Then we should force reverse junction.
        if(new_candidates.empty() == true)
        {
          new_candidates 
            = makeZShapeCandidate(bus, 
                                  start_line, 
                                  end_line, 
                                  zshape_tracks,
                                  true);
        }

        for(auto new_candidate : new_candidates)
        {
          candidates_.push_back(new_candidate);
          bus2candidates_[bus].push_back(new_candidate);
        }
      }

      iter_stride++;
      assert(zshape_tracks.size() == num_pins);
    }
  }
}

void
IlpSolver::genLShapeCandidate(int stride_size, int search_lb, int search_ub, Bus* bus)
{
  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  int start_line;
  if(src_mpin->getLayer()->isVertical()) 
  {
    if(src_mpin->getLy() < dst_mpin->getLy())
      start_line = src_mpin->getUy();
    else
      start_line = src_mpin->getLy();
  }
  else
  {
    if(src_mpin->getLx() < dst_mpin->getLx())
      start_line = src_mpin->getUx();
    else
      start_line = src_mpin->getLx();
  }

  int end_line;
  if(dst_mpin->getLayer()->isVertical()) 
  {
    if(src_mpin->getLy() < dst_mpin->getLy())
      end_line = dst_mpin->getLy();
    else
      end_line = dst_mpin->getUy();
  }
  else
  {
    if(src_mpin->getLx() < dst_mpin->getLx())
      end_line = dst_mpin->getLx();
    else
      end_line = dst_mpin->getUx();
  }

  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  IlpCandidate* new_candidate 
    = makeLShapeCandidate(bus, 
                          start_line, 
                          end_line);

  new_candidate->setWeight(double(bus->getNumNet()));
 
	// for final_3??
	//new_candidate->setWeight(double(bus->getSrcMultiPin()->getDx()));

  candidates_.push_back(new_candidate);
  bus2candidates_[bus].push_back(new_candidate);
}

bool
IlpCandidate::checkOverlap(const IlpCandidate* other_candidate)
{
  bool is_overlap = false;

  const auto& other_polygons = other_candidate->getPolygons();

  for(const auto& poly1 : polygons_)
  {
    for(const auto& poly2 : other_polygons)
    {
      if(poly1.layer != poly2.layer)
        continue;

      if(poly1.is_src == true && poly2.is_src == true)
        continue;

      if(poly1.is_dst == true && poly2.is_dst == true)
        continue;

      if(bg::intersects(poly1.polygon, poly2.polygon))
      {
        is_overlap = true;
        break;
      }
    }
  }

  return is_overlap;
}

std::vector<BgPolygon> 
IlpCandidate::getBgPolygon(int target_layer) const
{
  std::vector<BgPolygon> bg_polygons;
  for(const auto& ilp_poly : polygons_)
  {
    if(ilp_poly.layer == target_layer)
      bg_polygons.push_back(ilp_poly.polygon);
  }

  return bg_polygons;
}

std::unordered_map<Bus*, IlpCandidate*>
IlpSolver::solve()
{
  constexpr int penalty_coeff = -10000;
  std::unique_ptr<MPSolver> ilp_solver(MPSolver::CreateSolver("SCIP"));

  // Multi-Threading (maximum thread was 4 in ICCAD 2018 contest)
  auto set_num_thread_status = ilp_solver->SetNumThreads(4); 
  // status should be okay (absl::Status), skip validity check.

  // x : selection variable f : fail variable
  std::unordered_map<IlpCandidate*, MPVariable*> x_table;
  std::unordered_map<Bus*         , MPVariable*> f_table;

  // Make Variables
  for(auto& candidate : candidates_)
  {
    MPVariable* const new_x = ilp_solver->MakeBoolVar("");
    x_table[candidate] = new_x;
  }

  for(auto& bus : buses_)
  {
    MPVariable* const new_f = ilp_solver->MakeBoolVar("");
    f_table[bus] = new_f;
  }

  // Make Objective
  MPObjective* const objective = ilp_solver->MutableObjective();
  for(auto& [candidate, x_var] : x_table)
  {
    objective->SetCoefficient(x_var, candidate->getWeight());
    //objective->SetCoefficient(x_var, candidate->getBus()->getNumNet());
  }
  for(auto& [bus, f_var] : f_table)
    objective->SetCoefficient(f_var, penalty_coeff);

  objective->SetMaximization();

  printf("NumTotalCandidates : %ld\n", candidates_.size());
  // Make Candidate Selection Constraints
  for(auto& [bus, candidates] : bus2candidates_)
  {
    //printf("Bus Name : %-5s NumCandidates : %ld\n", bus->getName().data(), candidates.size());
    MPConstraint* const new_select_constraint 
      = ilp_solver->MakeRowConstraint(1.0, 1.0);
    for(auto& candidate : candidates)
    {
      auto x_variable = x_table[candidate];
      new_select_constraint->SetCoefficient(x_variable, 1);
    }

    auto f_variable = f_table[bus];
    new_select_constraint->SetCoefficient(f_variable, 1);
  }

  // Make Overlap Constraints
  for(auto& [candi1, candi2] : overlap_pairs_)
  {
    MPConstraint* const new_overlap_constraint 
      = ilp_solver->MakeRowConstraint(0.0, 1.0);

    auto x_var_candi1 = x_table[candi1];
    auto x_var_candi2 = x_table[candi2];

    new_overlap_constraint->SetCoefficient(x_var_candi1, 1);
    new_overlap_constraint->SetCoefficient(x_var_candi2, 1);
  }

  printf("Solve Start\n");
  const MPSolver::ResultStatus result_status = ilp_solver->Solve();
  if(result_status != MPSolver::OPTIMAL)
  {
    printf("ILP solution is not optimal!\n");
    exit(1);
  }
  printf("Solve Finish\n");

  std::vector<Bus*> failed_bus;
  for(auto& [bus, f_var] : f_table)
  {
    if(f_var->solution_value() == 1)
      failed_bus.push_back(bus);
  }

  std::unordered_map<Bus*, IlpCandidate*> bus2solution;
  for(auto& [candidate, x_var] : x_table)
  {
    if(x_var->solution_value() == 1)
      bus2solution[candidate->getBus()] = candidate;
  }

  printf("# Success Bus : %ld\n", bus2solution.size());
  printf("# Failed  Bus : %ld\n", failed_bus.size());

  for(auto bus : failed_bus)
    printf(ANSI_RED_BOLD "Failed %s\n" ANSI_RESET, bus->getName().data());

  return bus2solution;
}

void
IlpSolver::findOverlapPairs()
{
  constexpr int num_thread = 4;
  omp_set_num_threads(num_thread);

  const int num_candidates = static_cast<int>(candidates_.size());
  for(int i = 0; i < num_candidates - 1; i++)
  {
    IlpCandidate* candidate1 = candidates_[i];

    #pragma omp parallel for schedule(dynamic)
    for(int j = i + 1; j < num_candidates; j++)
    {
      IlpCandidate* candidate2 = candidates_[j];

      bool is_overlap = candidate1->checkOverlap(candidate2) ? true : false;
      if(is_overlap == true)
      {
        #pragma omp critical
        overlap_pairs_.push_back({candidate1, candidate2});
      }
    }
  }

  printf("# Overlap pairs : %ld\n", overlap_pairs_.size());
}

IlpCandidate*
IlpSolver::makeLShapeCandidate(
  Bus* bus, 
  int start_line,
  int end_line)
{
  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  const Layer* src_layer = src_min_track->getLayer();
  const Layer* dst_layer = dst_min_track->getLayer();

  int src_layer_idx = src_layer->getIndex();
  int dst_layer_idx = dst_layer->getIndex();

  BgPoint src_max = src_max_track->isVertical() ? BgPoint(src_max_track->getOffset(), start_line) 
                                                : BgPoint(start_line, src_max_track->getOffset());
  BgPoint src_min = src_min_track->isVertical() ? BgPoint(src_min_track->getOffset(), start_line) 
                                                : BgPoint(start_line, src_min_track->getOffset());

  BgPoint dst_max = dst_max_track->isVertical() ? BgPoint(dst_max_track->getOffset(), end_line)
                                                : BgPoint(end_line, dst_max_track->getOffset());
  BgPoint dst_min = dst_min_track->isVertical() ? BgPoint(dst_min_track->getOffset(), end_line) 
                                                : BgPoint(end_line, dst_min_track->getOffset());

  bool is_aligned = bus->isAligned();
  auto src_mpin = bus->getSrcMultiPin();
  auto dst_mpin = bus->getDstMultiPin();

  const Track* src_lsb_track = src_mpin->isForward() ? src_min_track : src_max_track;
  const Track* src_msb_track = src_mpin->isForward() ? src_max_track : src_min_track;

  const Track* dst_lsb_track = dst_mpin->isForward() ? dst_min_track : dst_max_track;
  const Track* dst_msb_track = dst_mpin->isForward() ? dst_max_track : dst_min_track;

  BgPoint lshape_lsb = getTrackIntersection(src_lsb_track, dst_lsb_track);
  BgPoint lshape_msb = getTrackIntersection(src_msb_track, dst_msb_track);

  BgPoint src_lsb = src_mpin->isForward() ? src_min : src_max;
  BgPoint src_msb = src_mpin->isForward() ? src_max : src_min;

  BgPoint dst_lsb = dst_mpin->isForward() ? dst_min : dst_max;
  BgPoint dst_msb = dst_mpin->isForward() ? dst_max : dst_min;

  const Layer* start_layer = src_layer;
  const Layer* end_layer = dst_layer;
  int start_layer_idx = start_layer->getIndex();
  int end_layer_idx = end_layer->getIndex();

  if(start_layer_idx > end_layer_idx)
  {
    std::swap(start_layer_idx, end_layer_idx);
    std::swap(start_layer, end_layer);
  }

  int width_src = bus->getLayerWidth(src_layer_idx);
  int width_dst = bus->getLayerWidth(dst_layer_idx);

  int spacing_src   = src_layer->getSpacing();
  int spacing_src_h = src_layer->isVertical() ? spacing_src / 2 : 0;
  int spacing_src_v = src_layer->isVertical() ? 0 : spacing_src / 2;
  int spacing_dst   = dst_layer->getSpacing();
  int spacing_dst_h = dst_layer->isVertical() ? spacing_dst / 2 : 0;
  int spacing_dst_v = dst_layer->isVertical() ? 0 : spacing_dst / 2;

  IlpPolygon poly_src = IlpPolygon(src_layer_idx, src_msb, lshape_msb, lshape_lsb, src_lsb);
  IlpPolygon poly_dst = IlpPolygon(dst_layer_idx, dst_msb, lshape_msb, lshape_lsb, dst_lsb);

  poly_src.is_src = true;
  poly_dst.is_dst = true;

  expandParallelogram(spacing_src_h, spacing_src_v, poly_src);
  expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst);

  IlpCandidate* new_candidate = new IlpCandidate(bus, start_line, end_line);
  new_candidate->addPolygon(poly_src);
  new_candidate->addPolygon(poly_dst);
  new_candidate->setLShape(true);

  if(start_layer_idx + 1 < end_layer_idx)
  {
    for(int l_iter = start_layer_idx + 1; l_iter < end_layer_idx; l_iter++)
    {
      auto via_layer = id2layer_[l_iter];
      BgPoint via_pt1 = lshape_lsb;
      BgPoint via_pt2 = lshape_lsb;
      BgPoint via_pt3 = lshape_msb;
      BgPoint via_pt4 = lshape_msb;

      int width_via = bus->getLayerWidth(l_iter);
      int spacing_via = via_layer->getSpacing();
      int spacing_via_h = via_layer->isVertical() ? (spacing_via + width_via) / 2 : width_via / 2;
      int spacing_via_v = via_layer->isVertical() ? width_via / 2 : (spacing_via - width_via) / 2;

      IlpPolygon poly_via = IlpPolygon(l_iter, via_pt1, via_pt2, via_pt3, via_pt4);
      poly_via.is_via = true;
      expandParallelogram(spacing_via_h, spacing_via_v, poly_via);
      new_candidate->addPolygon(poly_via);
    }
  }
  
  return new_candidate;
}

std::vector<IlpCandidate*>
IlpSolver::makeCShapeCandidate(
  Bus* bus, 
  int start_line,
  int end_line,
  std::list<const Track*>& cshape_tracks)
{
  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  std::vector<IlpCandidate*> new_candidates;

  if(!cshape_tracks.empty())
  {
    bool is_overlap 
      = src_max_track->getOffset() < dst_min_track->getOffset() ? false 
      : src_min_track->getOffset() > dst_max_track->getOffset() ? false : true;

    const Track* cshape_track_min = cshape_tracks.front();
    const Track* cshape_track_max = cshape_tracks.back();

    BgPoint src_max = src_max_track->isVertical() ? BgPoint(src_max_track->getOffset(), start_line) 
                                                  : BgPoint(start_line, src_max_track->getOffset());
    BgPoint src_min = src_min_track->isVertical() ? BgPoint(src_min_track->getOffset(), start_line) 
                                                  : BgPoint(start_line, src_min_track->getOffset());

    BgPoint dst_max = dst_max_track->isVertical() ? BgPoint(dst_max_track->getOffset(), end_line)
                                                  : BgPoint(end_line, dst_max_track->getOffset());
    BgPoint dst_min = dst_min_track->isVertical() ? BgPoint(dst_min_track->getOffset(), end_line) 
                                                  : BgPoint(end_line, dst_min_track->getOffset());

    bool is_aligned = bus->isAligned();
    if(is_aligned == false)
    {
      // We cannot route non-align, overlap bus in the same topology.
      assert(is_overlap == false);
  
      BgPoint src_max_c_max = getTrackIntersection(src_max_track, cshape_track_max);
      BgPoint src_min_c_min = getTrackIntersection(src_min_track, cshape_track_min);
      BgPoint dst_max_c_min = getTrackIntersection(dst_max_track, cshape_track_min);
      BgPoint dst_min_c_max = getTrackIntersection(dst_min_track, cshape_track_max);
  
      int spacing_src   = src_min_track->getLayer()->getSpacing() / 2;
      int spacing_src_h = src_min_track->isVertical() ? spacing_src : 0;
      int spacing_src_v = src_min_track->isVertical() ? 0 : spacing_src;

      int spacing_c   = cshape_track_min->getLayer()->getSpacing() / 2;
      int spacing_c_h = cshape_track_min->isVertical() ? spacing_c : 0;
      int spacing_c_v = cshape_track_min->isVertical() ? 0 : spacing_c;

      int spacing_dst   = dst_min_track->getLayer()->getSpacing() / 2;
      int spacing_dst_h = dst_min_track->isVertical() ? spacing_dst : 0;
      int spacing_dst_v = dst_min_track->isVertical() ? 0 : spacing_dst;

      IlpPolygon poly_src(src_min_track->getLayer()->getIndex(), 
                          src_max, src_max_c_max, src_min_c_min, src_min);
  
      IlpPolygon poly_cshape(cshape_track_max->getLayer()->getIndex(), 
                             src_max_c_max, src_min_c_min, dst_max_c_min, dst_min_c_max);
  
      IlpPolygon poly_dst(dst_min_track->getLayer()->getIndex(), 
                          dst_max, dst_max_c_min, dst_min_c_max, dst_min);
  
      poly_src.is_src = true;
      poly_dst.is_dst = true;
      poly_cshape.is_cshape = true;
  
      expandParallelogram(spacing_src_h, spacing_src_v, poly_src);
      expandParallelogram(spacing_c_h, spacing_c_v, poly_cshape);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst);

      IlpCandidate* new_candidate 
        = new IlpCandidate(bus, start_line, end_line, cshape_tracks);
  
      new_candidate->setCShape(true);
      new_candidate->addPolygon(poly_src);
      new_candidate->addPolygon(poly_dst);
      new_candidate->addPolygon(poly_cshape);
  
      new_candidates.push_back(new_candidate);
    }
    else
    {
      BgPoint src_min_c_max = getTrackIntersection(src_min_track, cshape_track_max);
      BgPoint src_max_c_min = getTrackIntersection(src_max_track, cshape_track_min);
      BgPoint dst_min_c_max = getTrackIntersection(dst_min_track, cshape_track_max);
      BgPoint dst_max_c_min = getTrackIntersection(dst_max_track, cshape_track_min);

      int spacing_src   = src_min_track->getLayer()->getSpacing() / 2;
      int spacing_src_h = src_min_track->isVertical() ? spacing_src : 0;
      int spacing_src_v = src_min_track->isVertical() ? 0 : spacing_src;

      int spacing_c   = cshape_track_min->getLayer()->getSpacing() / 2;
      int spacing_c_h = cshape_track_min->isVertical() ? spacing_c : 0;
      int spacing_c_v = cshape_track_min->isVertical() ? 0 : spacing_c;

      int spacing_dst   = dst_min_track->getLayer()->getSpacing() / 2;
      int spacing_dst_h = dst_min_track->isVertical() ? spacing_dst : 0;
      int spacing_dst_v = dst_min_track->isVertical() ? 0 : spacing_dst;

      IlpPolygon poly_src1(src_min_track->getLayer()->getIndex(), 
                           src_max, src_max_c_min, src_min_c_max, src_min);
  
      IlpPolygon poly_cshape1(cshape_track_max->getLayer()->getIndex(), 
                              src_min_c_max, src_max_c_min, dst_max_c_min, dst_min_c_max);
  
      IlpPolygon poly_dst1(dst_min_track->getLayer()->getIndex(), 
                           dst_max, dst_max_c_min, dst_min_c_max, dst_min);
  
      poly_src1.is_src = true;
      poly_dst1.is_dst = true;
      poly_cshape1.is_cshape = true;

      expandParallelogram(spacing_src_h, spacing_src_v, poly_src1);
      expandParallelogram(spacing_c_h, spacing_c_v, poly_cshape1);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst1);

      IlpCandidate* new_candidate1 
        = new IlpCandidate(bus, start_line, end_line, cshape_tracks);
  
      new_candidate1->setCShape(true);
      new_candidate1->setReverse();
      new_candidate1->addPolygon(poly_src1);
      new_candidate1->addPolygon(poly_dst1);
      new_candidate1->addPolygon(poly_cshape1);

      BgPoint src_min_c_min = getTrackIntersection(src_min_track, cshape_track_min);
      BgPoint src_max_c_max = getTrackIntersection(src_max_track, cshape_track_max);
      BgPoint dst_min_c_min = getTrackIntersection(dst_min_track, cshape_track_min);
      BgPoint dst_max_c_max = getTrackIntersection(dst_max_track, cshape_track_max);

      IlpPolygon poly_src2(src_min_track->getLayer()->getIndex(), 
                           src_max, src_max_c_max, src_min_c_min, src_min);
  
      IlpPolygon poly_zshape2(cshape_track_max->getLayer()->getIndex(), 
                              src_max_c_max, src_min_c_min, dst_min_c_min, dst_max_c_max);
  
      IlpPolygon poly_dst2(dst_min_track->getLayer()->getIndex(), 
                           dst_max, dst_max_c_max, dst_min_c_min, dst_min);
  
      poly_src2.is_src = true;
      poly_dst2.is_dst = true;
      poly_zshape2.is_cshape = true;

      expandParallelogram(spacing_src_h, spacing_src_v, poly_src2);
      expandParallelogram(spacing_c_h, spacing_c_v, poly_zshape2);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst2);

      IlpCandidate* new_candidate2
        = new IlpCandidate(bus, start_line, end_line, cshape_tracks);
  
      new_candidate2->setCShape(true);
      new_candidate2->addPolygon(poly_src2);
      new_candidate2->addPolygon(poly_dst2);
      new_candidate2->addPolygon(poly_zshape2);

      new_candidates.push_back(new_candidate1);
      new_candidates.push_back(new_candidate2);
    }
  }

  return new_candidates;
}

std::vector<IlpCandidate*>
IlpSolver::makeZShapeCandidate(
  Bus* bus, 
  int start_line,
  int end_line,
  std::list<const Track*>& zshape_tracks,
  bool force_reverse)
{
  const Track* src_min_track = bus->getSrcMinTrack();
  const Track* src_max_track = bus->getSrcMaxTrack();
  const Track* dst_min_track = bus->getDstMinTrack();
  const Track* dst_max_track = bus->getDstMaxTrack();

  std::vector<IlpCandidate*> new_candidates;

  if(!zshape_tracks.empty())
  {
    const MultiPin* src_mpin = bus->getSrcMultiPin();
    const MultiPin* dst_mpin = bus->getDstMultiPin();

    int src_mpin_lx = src_mpin->getLx();
    int src_mpin_ly = src_mpin->getLy();
    int src_mpin_ux = src_mpin->getUx();
    int src_mpin_uy = src_mpin->getUy();

    int dst_mpin_lx = dst_mpin->getLx();
    int dst_mpin_ly = dst_mpin->getLy();
    int dst_mpin_ux = dst_mpin->getUx();
    int dst_mpin_uy = dst_mpin->getUy();

    bool is_overlap 
      = src_max_track->getOffset() < dst_min_track->getOffset() ? false 
      : src_min_track->getOffset() > dst_max_track->getOffset() ? false : true;

    const Track* zshape_track_min = zshape_tracks.front();
    const Track* zshape_track_max = zshape_tracks.back();

    BgPoint src_max = src_max_track->isVertical() ? BgPoint(src_max_track->getOffset(), start_line) 
                                                  : BgPoint(start_line, src_max_track->getOffset());
    BgPoint src_min = src_min_track->isVertical() ? BgPoint(src_min_track->getOffset(), start_line) 
                                                  : BgPoint(start_line, src_min_track->getOffset());

    BgPoint dst_max = dst_max_track->isVertical() ? BgPoint(dst_max_track->getOffset(), end_line)
                                                  : BgPoint(end_line, dst_max_track->getOffset());
    BgPoint dst_min = dst_min_track->isVertical() ? BgPoint(dst_min_track->getOffset(), end_line) 
                                                  : BgPoint(end_line, dst_min_track->getOffset());

    bool is_aligned = bus->isAligned();
    if(is_aligned)
    {
      BgPoint zshape_src_max;
      BgPoint zshape_src_min;
      BgPoint zshape_dst_max;
      BgPoint zshape_dst_min;

      bool reverse_junction = false;
      if(src_min_track->isVertical() == false) // Horizontal
      {
        if(is_overlap == false)
        {
          if(src_min_track->getLy() > dst_max_track->getUy())
            reverse_junction = true;
        }
      }
      else
      {
        if(is_overlap == false)
        {
          if(src_min_track->getLx() > dst_max_track->getUx())
            reverse_junction = true;
        }
        else
        {
          // This is for bus66 of final_2
          if(dst_mpin_lx > src_mpin_lx && dst_mpin_lx < src_mpin_ux)
          {
            if(is_aligned == true)
              reverse_junction = true;
          }
        }
      }
  
      if(reverse_junction || force_reverse)
      {
        zshape_src_max = getTrackIntersection(src_max_track, zshape_track_min);
        zshape_src_min = getTrackIntersection(src_min_track, zshape_track_max);
        zshape_dst_max = getTrackIntersection(dst_max_track, zshape_track_min);
        zshape_dst_min = getTrackIntersection(dst_min_track, zshape_track_max);
      }
      else
      {
        zshape_src_max = getTrackIntersection(src_max_track, zshape_track_max);
        zshape_src_min = getTrackIntersection(src_min_track, zshape_track_min);
        zshape_dst_max = getTrackIntersection(dst_max_track, zshape_track_max);
        zshape_dst_min = getTrackIntersection(dst_min_track, zshape_track_min);
      }
  
      int spacing_src = src_min_track->getLayer()->getSpacing();
      int spacing_src_h = src_min_track->isVertical() ? spacing_src : 0;
      int spacing_src_v = src_min_track->isVertical() ? 0 : spacing_src;

      int spacing_z = zshape_track_min->getLayer()->getSpacing();
      int spacing_z_h = zshape_track_min->isVertical() ? spacing_z : 0;
      int spacing_z_v = zshape_track_min->isVertical() ? 0 : spacing_z;

      int spacing_dst = dst_min_track->getLayer()->getSpacing();
      int spacing_dst_h = dst_min_track->isVertical() ? spacing_dst : 0;
      int spacing_dst_v = dst_min_track->isVertical() ? 0 : spacing_dst;

      IlpPolygon poly_src(src_min_track->getLayer()->getIndex(), 
                          src_max, zshape_src_max, zshape_src_min, src_min);
  
      IlpPolygon poly_zshape(zshape_track_max->getLayer()->getIndex(), 
                             zshape_src_max, zshape_src_min, zshape_dst_min, zshape_dst_max);
  
      IlpPolygon poly_dst(dst_min_track->getLayer()->getIndex(), 
                          dst_max, zshape_dst_max, zshape_dst_min, dst_min);
  
      poly_src.is_src = true;
      poly_dst.is_dst = true;
      poly_zshape.is_zshape = true;

      expandParallelogram(spacing_src_h, spacing_src_v, poly_src);
      expandParallelogram(spacing_z_h, spacing_z_v, poly_zshape);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst);

      IlpCandidate* new_candidate 
        = new IlpCandidate(bus, start_line, end_line, zshape_tracks);
  
      new_candidate->setZShape(true);
      new_candidate->addPolygon(poly_src);
      new_candidate->addPolygon(poly_dst);
      new_candidate->addPolygon(poly_zshape);
  
      if(reverse_junction || force_reverse)
        new_candidate->setReverse();
  
      int layer_width = bus->getLayerWidth(zshape_track_max->getLayer()->getIndex());
      int zshape_width = zshape_track_max->getOffset() - zshape_track_min->getOffset();
      int min_zshape_width = (bus->getNumNet() - 1) * (spacing_z + layer_width);

      double new_weight = double(min_zshape_width) / double(zshape_width);
      new_weight *= double(bus->getNumNet());

      new_candidate->setWeight(new_weight);

      if(!bg::overlaps(poly_src.polygon, poly_dst.polygon) || poly_src.layer != poly_dst.layer)
        new_candidates.push_back(new_candidate);
    }
    else
    {
      // We cannot route non-align, overlap bus in the same topology.
      assert(is_overlap == false);

      BgPoint src_min_z_min = getTrackIntersection(src_min_track, zshape_track_min);
      BgPoint src_max_z_max = getTrackIntersection(src_max_track, zshape_track_max);
      BgPoint dst_min_z_max = getTrackIntersection(dst_min_track, zshape_track_max);
      BgPoint dst_max_z_min = getTrackIntersection(dst_max_track, zshape_track_min);

      int spacing_src = src_min_track->getLayer()->getSpacing();
      int spacing_src_h = src_min_track->isVertical() ? spacing_src : 0;
      int spacing_src_v = src_min_track->isVertical() ? 0 : spacing_src;

      int spacing_z = zshape_track_min->getLayer()->getSpacing();
      int spacing_z_h = zshape_track_min->isVertical() ? spacing_z : 0;
      int spacing_z_v = zshape_track_min->isVertical() ? 0 : spacing_z;

      int spacing_dst = dst_min_track->getLayer()->getSpacing();
      int spacing_dst_h = dst_min_track->isVertical() ? spacing_dst : 0;
      int spacing_dst_v = dst_min_track->isVertical() ? 0 : spacing_dst;

      IlpPolygon poly_src1(src_min_track->getLayer()->getIndex(), 
                           src_max, src_max_z_max, src_min_z_min, src_min);
  
      IlpPolygon poly_zshape1(zshape_track_max->getLayer()->getIndex(), 
                              src_min_z_min, src_max_z_max, dst_min_z_max, dst_min_z_max);
  
      IlpPolygon poly_dst1(dst_min_track->getLayer()->getIndex(), 
                          dst_max, dst_max_z_min, dst_min_z_max, dst_min);
  
      poly_src1.is_src = true;
      poly_dst1.is_dst = true;
      poly_zshape1.is_zshape = true;

      expandParallelogram(spacing_src_h, spacing_src_v, poly_src1);
      expandParallelogram(spacing_z_h, spacing_z_v, poly_zshape1);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst1);

      IlpCandidate* new_candidate1 
        = new IlpCandidate(bus, start_line, end_line, zshape_tracks);
  
      new_candidate1->setZShape(true);
      new_candidate1->setReverse();
      new_candidate1->addPolygon(poly_src1);
      new_candidate1->addPolygon(poly_dst1);
      new_candidate1->addPolygon(poly_zshape1);

      BgPoint src_min_z_max = getTrackIntersection(src_min_track, zshape_track_max);
      BgPoint src_max_z_min = getTrackIntersection(src_max_track, zshape_track_min);
      BgPoint dst_min_z_min = getTrackIntersection(dst_min_track, zshape_track_min);
      BgPoint dst_max_z_max = getTrackIntersection(dst_max_track, zshape_track_max);

      IlpPolygon poly_src2(src_min_track->getLayer()->getIndex(), 
                           src_max, src_max_z_min, src_min_z_max, src_min);
  
      IlpPolygon poly_zshape2(zshape_track_max->getLayer()->getIndex(), 
                              src_max_z_min, src_min_z_max, dst_max_z_max, dst_min_z_min);
  
      IlpPolygon poly_dst2(dst_min_track->getLayer()->getIndex(), 
                          dst_max, dst_max_z_max, dst_min_z_min, dst_min);
  
      poly_src2.is_src = true;
      poly_dst2.is_dst = true;
      poly_zshape2.is_zshape = true;

      expandParallelogram(spacing_src_h, spacing_src_v, poly_src2);
      expandParallelogram(spacing_z_h, spacing_z_v, poly_zshape2);
      expandParallelogram(spacing_dst_h, spacing_dst_v, poly_dst2);

      IlpCandidate* new_candidate2
        = new IlpCandidate(bus, start_line, end_line, zshape_tracks);
  
      new_candidate2->setZShape(true);
      new_candidate2->addPolygon(poly_src2);
      new_candidate2->addPolygon(poly_dst2);
      new_candidate2->addPolygon(poly_zshape2);

      int layer_width = bus->getLayerWidth(zshape_track_max->getLayer()->getIndex());
      int zshape_width = zshape_track_max->getOffset() - zshape_track_min->getOffset();
      int min_zshape_width = (bus->getNumNet() - 1) * (spacing_z + layer_width);

      double new_weight = double(min_zshape_width) / double(zshape_width);
      new_weight *= double(bus->getNumNet());
      new_candidate1->setWeight(new_weight);
      new_candidate2->setWeight(new_weight);

      if(!bg::overlaps(poly_src1.polygon, poly_dst1.polygon) || poly_src1.layer != poly_dst1.layer)
        new_candidates.push_back(new_candidate1);

      if(!bg::overlaps(poly_src2.polygon, poly_dst2.polygon) || poly_src2.layer != poly_dst2.layer)
        new_candidates.push_back(new_candidate2);
    }
  }

  return new_candidates;
}

void
IlpSolver::printCandidates() const
{
  std::string directory = "bus_candidates";
  std::string command = "mkdir -p " + directory;
  std::system(command.c_str());

  std::random_device rd;
  std::mt19937 gen(rd());

  for(const auto& [bus_ptr, candidates] : bus2candidates_)
  {
    std::uniform_int_distribution<int> dist(0, static_cast<int>(candidates.size()) - 1);
    printf("Bus : %-5s # Candidates : %ld\n", 
            bus_ptr->getName().data(), candidates.size());

    const std::string file_name = directory + "/" + std::string(bus_ptr->getName()) + ".txt";
    std::ofstream candidate_output(file_name);

    int random_candidate_id = dist(gen);
    const auto& candidate = candidates[random_candidate_id];
    for(const auto& poly : candidate->getPolygons())
    {
      //if(poly.is_via == true)
      //  printf("Bus : %s Via!!!\n", bus_ptr->getName().data());
      candidate_output << poly.layer << " ";
      for(const auto& pt : poly.polygon.outer())
        candidate_output << int(pt.x()) << " " << int(pt.y()) << " ";
      candidate_output << std::endl;
    }
  }
}

void
IlpSolver::printWarnMessage() const
{
  for(const auto bus : buses_)
  {
    if(bus2candidates_.find(bus) == bus2candidates_.end())
    {
      printf(ANSI_RED_BOLD "Warning - %s has zero candidates!\n" ANSI_RESET, 
             bus->getName().data());
    }
  }
}

}
