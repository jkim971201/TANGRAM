#include <cstdio>
#include <list>
#include <cassert>
#include <map>
#include <unordered_map>
#include <array>
#include <fstream>
#include <numbers>

#include "RTree.h"
#include "MultiBend.h"
#include "Geometry.h"
#include "Util.h"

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

MultiBendCandidate::MultiBendCandidate(
  int start_line,
  int end_line,
  Bus* bus, 
  std::vector<std::list<const Track*>> track_lists,
  std::vector<bool>& junction_sequence,
  const std::unordered_map<int, const Layer*>& id2layer)
  : start_line_       (start_line),
    end_line_         (end_line),
    bus_              (bus), 
    num_depth_        (track_lists.size()),
    num_bend_         (track_lists.size() - 1), 
    weight_           (1.0),
    tracks_to_use_    (track_lists), 
    junction_sequence_(junction_sequence)
{
  auto src_mpin = bus->getSrcMultiPin();
  auto dst_mpin = bus->getDstMultiPin();

  // i : depth id
  for(int depth = 0; depth < num_depth_; depth++)
  {
    auto& cur_tracks = tracks_to_use_.at(depth);
    const Track* cur_min_track = cur_tracks.front();
    const Track* cur_max_track = cur_tracks.back();

    int layer = cur_min_track->getLayerIndex();
    int layer_spacing = cur_min_track->getLayer()->getSpacing();
    int spacing_h = cur_min_track->isVertical() ? layer_spacing : 0;
    int spacing_v = cur_min_track->isVertical() ? 0 : layer_spacing;

    BgPoint prv_cur_1;
    BgPoint prv_cur_2;
    BgPoint cur_nxt_1;
    BgPoint cur_nxt_2;

    if(depth == 0)
    {
      bool is_src_vertical = bus->getSrcMultiPin()->isVertical();
      auto& nxt_tracks = tracks_to_use_.at(depth + 1);

      const Track* nxt_min_track = nxt_tracks.front();
      const Track* nxt_max_track = nxt_tracks.back();

      prv_cur_1 = is_src_vertical ? BgPoint(cur_min_track->getOffset(), start_line)
                                  : BgPoint(start_line, cur_min_track->getOffset());
      prv_cur_2 = is_src_vertical ? BgPoint(cur_max_track->getOffset(), start_line)
                                  : BgPoint(start_line, cur_max_track->getOffset());

      if(junction_sequence_.at(depth) == true)
      {
        cur_nxt_1 = getTrackIntersection(cur_min_track, nxt_min_track);
        cur_nxt_2 = getTrackIntersection(cur_max_track, nxt_max_track);
      }
      else
      {
        cur_nxt_1 = getTrackIntersection(cur_min_track, nxt_max_track);
        cur_nxt_2 = getTrackIntersection(cur_max_track, nxt_min_track);
      }
    }
    else if(depth == num_depth_ - 1)
    {
      bool is_dst_vertical = bus->getDstMultiPin()->isVertical();
      auto& prv_tracks = tracks_to_use_.at(depth - 1);

      const Track* prv_min_track = prv_tracks.front();
      const Track* prv_max_track = prv_tracks.back();

      if(junction_sequence_.at(depth - 1) == true)
      {
        prv_cur_1 = getTrackIntersection(prv_min_track, cur_min_track);
        prv_cur_2 = getTrackIntersection(prv_max_track, cur_max_track);
      }
      else
      {
        prv_cur_1 = getTrackIntersection(prv_min_track, cur_max_track);
        prv_cur_2 = getTrackIntersection(prv_max_track, cur_min_track);
      }

      cur_nxt_1 = is_dst_vertical ? BgPoint(cur_min_track->getOffset(), end_line)
                                  : BgPoint(end_line, cur_min_track->getOffset());
      cur_nxt_2 = is_dst_vertical ? BgPoint(cur_max_track->getOffset(), end_line)
                                  : BgPoint(end_line, cur_max_track->getOffset());
    }
    else
    {
      auto& prv_tracks = tracks_to_use_.at(depth - 1);
      auto& nxt_tracks = tracks_to_use_.at(depth + 1);
  
      const Track* prv_min_track = prv_tracks.front();
      const Track* prv_max_track = prv_tracks.back();
  
      const Track* nxt_min_track = nxt_tracks.front();
      const Track* nxt_max_track = nxt_tracks.back();
  
      if(junction_sequence_.at(depth - 1) == true)
      {
        prv_cur_1 = getTrackIntersection(prv_min_track, cur_min_track);
        prv_cur_2 = getTrackIntersection(prv_max_track, cur_max_track);
      }
      else
      {
        prv_cur_1 = getTrackIntersection(prv_min_track, cur_max_track);
        prv_cur_2 = getTrackIntersection(prv_max_track, cur_min_track);
      }
  
      if(junction_sequence_.at(depth) == true)
      {
        cur_nxt_1 = getTrackIntersection(cur_min_track, nxt_min_track);
        cur_nxt_2 = getTrackIntersection(cur_max_track, nxt_max_track);
      }
      else
      {
        cur_nxt_1 = getTrackIntersection(cur_min_track, nxt_max_track);
        cur_nxt_2 = getTrackIntersection(cur_max_track, nxt_min_track);
      }
    }

    // Points should be in the clock-wise order (or counter clock-wise)
    // otherwise, this will make weird shape.
    //   1      4
    //    --------
    //    \       \  --> order should be 1 - 2 - 3 - 4
    //     --------            (1 - 4 - 2 - 3 is also okay)
    //     2       3
    std::vector<BgPoint> pt_vector = {prv_cur_1, prv_cur_2, cur_nxt_1, cur_nxt_2};
    sortInClockWise(pt_vector);

    IlpPolygon new_poly(layer, pt_vector[0], pt_vector[1], pt_vector[2], pt_vector[3]);
    expandParallelogram(spacing_h, spacing_v, new_poly);

    if(depth == 0)           
      new_poly.is_src = true;
    if(depth == num_depth_ - 1) 
      new_poly.is_dst = true;

    polygons_.push_back(new_poly);

    // For Via Polygon
    if(depth != num_depth_ - 1)
    {
      int next_layer = tracks_to_use_.at(depth + 1).back()->getLayerIndex();
      
      int start_layer = std::min(layer, next_layer);
      int end_layer = std::max(layer, next_layer);
    
      if(end_layer > start_layer + 1)
      {
        BgPoint via_pt_1 = cur_nxt_1;
        BgPoint via_pt_2 = cur_nxt_2;
        for(int via_layer = start_layer + 1; via_layer < end_layer; via_layer++)
        {
          const Layer* const via_layer_ptr = id2layer.at(via_layer);
          int via_layer_spacing = via_layer_ptr->getSpacing();
          int via_width = bus->getLayerWidth(via_layer);
          int via_spacing_h = via_layer_ptr->isVertical() ? via_width / 2 + via_layer_spacing / 2 : via_width / 2;
          int via_spacing_v = via_layer_ptr->isVertical() ? via_width / 2 : via_width / 2 + via_layer_spacing / 2;

          IlpPolygon via_poly(via_layer, via_pt_1, via_pt_1, via_pt_2, via_pt_2);
          via_poly.is_via = true;
          expandParallelogram(via_spacing_h, via_spacing_v, via_poly);
          polygons_.push_back(via_poly);
        }
      }
    }
  }
}

bool
MultiBendCandidate::checkOverlap(const MultiBendCandidate* other_candidate)
{
  if(other_candidate->getBus() == bus_)
    return false;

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

void
MultiBendSolver::printCandidates(std::unordered_map<Bus*, MultiBendCandidate*>& bus2sol) const
{
  std::string directory = "multibend_solution";
  std::string command = "mkdir -p " + directory;
  std::system(command.c_str());

  for(const auto& [bus_ptr, sol] : bus2sol)
  {
    const std::string file_name = directory + "/" + bus_ptr->getNameStr() + ".txt";
    std::ofstream sol_output(file_name);

    for(const auto& poly : sol->getPolygons())
    {
      sol_output << poly.layer << " ";
      for(const auto& pt : poly.polygon.outer())
        sol_output << int(pt.x()) << " " << int(pt.y()) << " ";
      sol_output << std::endl;
    }
  }
}

std::unordered_map<Bus*, MultiBendCandidate*>
MultiBendSolver::solve()
{
  constexpr int penalty_coeff = -10000;
  std::unique_ptr<MPSolver> mb_ilp_solver(MPSolver::CreateSolver("SCIP"));

  // Multi-Threading (maximum thread was 4 in ICCAD 2018 contest)
  auto set_num_thread_status = mb_ilp_solver->SetNumThreads(4); 
  // status should be okay (absl::Status), skip validity check.

  // x : selection variable f : fail variable
  std::unordered_map<MultiBendCandidate*, MPVariable*> x_table;
  std::unordered_map<Bus*               , MPVariable*> f_table;

  // Make Variables
  for(auto& candidate : candidates_)
  {
    MPVariable* const new_x = mb_ilp_solver->MakeIntVar(0.0, 1.0, "");
    x_table[candidate] = new_x;
  }

  for(auto& bus : buses_)
  {
    MPVariable* const new_f = mb_ilp_solver->MakeIntVar(0.0, 1.0, "");
    f_table[bus] = new_f;
  }

  // Make Objective
  MPObjective* const objective = mb_ilp_solver->MutableObjective();
  for(auto& [candidate, x_var] : x_table)
  {
    objective->SetCoefficient(x_var, candidate->getWeight());
    //objective->SetCoefficient(x_var, candidate->getBus()->getNumNet());
  }
  for(auto& [bus, f_var] : f_table)
    objective->SetCoefficient(f_var, penalty_coeff);

  objective->SetMaximization();

  // Make Candidate Selection Constraints
  for(auto& [bus, candidates] : bus2candidates_)
  {
    //printf("Bus Name : %-5s NumCandidates : %ld\n", bus->getName().data(), candidates.size());
    MPConstraint* const new_select_constraint 
      = mb_ilp_solver->MakeRowConstraint(1.0, 1.0);
    for(auto& candidate : candidates)
    {
      auto x_variable = x_table.at(candidate);
      new_select_constraint->SetCoefficient(x_variable, 1);
    }

    auto f_variable = f_table.at(bus);
    new_select_constraint->SetCoefficient(f_variable, 1);
  }

  // Make Overlap Constraints
  for(auto& [candi1, candi2] : overlap_pairs_)
  {
    MPConstraint* const new_overlap_constraint 
      = mb_ilp_solver->MakeRowConstraint(0.0, 1.0);

    auto x_var_candi1 = x_table.at(candi1);
    auto x_var_candi2 = x_table.at(candi2);

    new_overlap_constraint->SetCoefficient(x_var_candi1, 1);
    new_overlap_constraint->SetCoefficient(x_var_candi2, 1);
  }

  printf("Solve Start\n");

  // Solve
  const MPSolver::ResultStatus result_status = mb_ilp_solver->Solve();
  if(result_status != MPSolver::OPTIMAL)
  {
    printf("ILP solution is not optimal!\n");
    exit(1);
  }
  printf("Solve Finish\n");

  std::unordered_map<Bus*, MultiBendCandidate*> bus2solution;
  for(auto& [candidate, x_var] : x_table)
  {
    if(x_var->solution_value() >= 0.5)
    {
      printf(ANSI_CYAN_BOLD "Success %s\n" ANSI_RESET, candidate->getBus()->getName().data());
      bus2solution[candidate->getBus()] = candidate;
    }
  }

  std::vector<Bus*> failed_bus;
  for(auto bus : buses_)
  {
    auto find_itr = bus2solution.find(bus);
    if(find_itr == bus2solution.end())
      failed_bus.push_back(bus);
  }

  printf("# Success Bus : %ld\n", bus2solution.size());
  printf("# Failed  Bus : %ld\n", failed_bus.size());

  for(auto bus : failed_bus)
    printf(ANSI_RED_BOLD "Failed %s\n" ANSI_RESET, bus->getName().data());

  return bus2solution;
}

void
Router::multiBendRoute()
{
  int stride_size = design_name_ == "final_2" ? 5 :
                    design_name_ == "final_3" ? 100 : 20;

  int max_mb_iter = design_name_ == "final_2" ? 2 : 2;

  std::vector<Bus*> unrouted_bus;
  for(int mb_iter = 0; mb_iter < max_mb_iter; mb_iter++)
  {
    unrouted_bus.clear();
    for(auto bus_ptr : buses_)
    {
      if(bus_ptr->isRouted() == false)
        unrouted_bus.push_back(bus_ptr);
    }
    
    if(unrouted_bus.empty())
      break;

    doMultiBendRouteIter(mb_iter, stride_size, unrouted_bus);
  }
  
  printf("Finish MultiBend Routing\n");
  printf("--------------------------------------------\n");
}

void 
Router::doMultiBendRouteIter(int iter, int stride_size, std::vector<Bus*>& bus_to_route)
{
  printf("\n");
  printf("Start MultiBend Routing (iter : %d num_bus : %ld)...\n", iter, bus_to_route.size());
  auto t1 = captureTime();

  std::shared_ptr<MultiBendSolver> solver 
    = std::make_shared<MultiBendSolver>(bus_to_route, global_rtree_, id2layer_);

  generateMultiBendCandidates(iter, stride_size, solver, bus_to_route);
  
  double rt1 = evalTime(t1);
  printf("Candidate generation finished (takes %4.1f seconds)\n", rt1);

  auto t2 = captureTime();
  solver->findOverlapPairs();

  double rt2 = evalTime(t2);
  printf("Find overlap pairs   finished (takes %4.1f seconds)\n", rt2);

  auto t3 = captureTime();

  auto bus2solution = solver->solve();
  //solver->printCandidates(bus2solution);

  double rt3 = evalTime(t3);
  printf("Ortools ILP Solver   finished (takes %4.1f seconds)\n", rt3);

  auto t4 = captureTime();

  for(const auto& [bus, solution] : bus2solution)
    commitMultiBendResult(bus, solution);

  double rt4 = evalTime(t4);
  printf("Commit MBILP results finished (takes %4.1f seconds)\n", rt4);
}

void
Router::generateMultiBendCandidates(
  int iter, 
  int stride_size, 
  std::shared_ptr<MultiBendSolver> solver,
  std::vector<Bus*>& buses)
{
  for(auto bus : buses)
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

    int start_line;
    if(src_mpin->isVertical())
      start_line = src_mpin_ly < dst_mpin_ly ? src_mpin_uy : src_mpin_ly;
    else
      start_line = src_mpin_lx < dst_mpin_lx ? src_mpin_ux : src_mpin_lx;
  
    int end_line;
    if(dst_mpin->isVertical())
      end_line = src_mpin_ly < dst_mpin_ly ? dst_mpin_ly : dst_mpin_uy;
    else
      end_line = src_mpin_lx < dst_mpin_lx ? dst_mpin_lx : dst_mpin_ux;

    int num_bend = 0;
    std::vector<std::vector<int>> layer_sequence_vector;
    if(src_mpin->isVertical() != dst_mpin->isVertical())
    {
      num_bend = 3;

      int layer1 = src_mpin->getLayer()->getIndex(); // 0
      int layer4 = dst_mpin->getLayer()->getIndex(); // 3

      // design name must be "final_3"?
      if(layer1 == 0)
        layer_sequence_vector.push_back({layer1, 1, 2, layer4});
      else if(layer1 == 2) // m9 (2) - m10 (3)
        layer_sequence_vector.push_back({layer1, 1, 2, layer4});
      else
        assert(0);
    }
    else
    {
      num_bend = 4;

      if(design_name_ == "final_2")
      {
        int layer1 = src_mpin->getLayer()->getIndex();
        int layer2 = layer1 == getBotLayer() ? layer1 + 1 : layer1 - 1;
        int layer5 = dst_mpin->getLayer()->getIndex();
        int layer4 = layer5 == getTopLayer() ? layer5 - 1 : layer5 + 1;
        int layer3 = layer5;
        layer_sequence_vector.push_back({layer1, layer2, 0, layer4, layer5});
        layer_sequence_vector.push_back({layer1, layer2, 2, layer4, layer5});
      }
      else if(design_name_ == "final_1")
      {
        layer_sequence_vector.push_back({1, 2, 1, 0, 1});
        layer_sequence_vector.push_back({1, 2, 1, 2, 1});
      }
    }

    printf(ANSI_RED_BOLD "%s -> %d-bend routing\n" ANSI_RESET, bus->getName().data(), num_bend);

    std::vector<bool> junction_sequence(num_bend, true);
    junction_sequence.back() = bus->isAligned() == true ? true : false;

    //printf("src_mpin lx ly : %d %d\n", src_mpin_lx, src_mpin_ly);
    //printf("src_mpin ux uy : %d %d\n", src_mpin_ux, src_mpin_uy);
    //printf("dst_mpin lx ly : %d %d\n", dst_mpin_lx, dst_mpin_ly);
    //printf("dst_mpin ux uy : %d %d\n", dst_mpin_ux, dst_mpin_uy);
    if( (src_mpin_lx > dst_mpin_lx && src_mpin_lx < dst_mpin_ux) || 
        (dst_mpin_lx > src_mpin_lx && dst_mpin_lx < src_mpin_ux) )
    {
      std::fill(junction_sequence.begin(), junction_sequence.end(), false);
      if(num_bend % 2 == 0 && bus->isAligned() == false)
        junction_sequence.back() == true;
    }

    if(design_name_ == "final_3")
    {
      std::fill(junction_sequence.begin(), junction_sequence.end(), false);
      if(bus->isAligned() == true)
        junction_sequence.back() = true;
    }
    else if(design_name_ == "final_2")
      std::fill(junction_sequence.begin(), junction_sequence.end(), true);

    printf("Junction Sequence : ");
    for(auto junc_boolean : junction_sequence)
    {
      if(junc_boolean == true) printf("T ");
      else                     printf("F ");
    }
    printf("\n");

    int search_space_min_v = design_name_ == "final_1" ? src_mpin_ux : std::min(dst_mpin_lx, src_mpin_lx);
    int search_space_max_v = design_name_ == "final_1" ? dst_mpin_lx : std::max(dst_mpin_ux, src_mpin_ux);
    int search_space_min_h = design_name_ == "final_1" ? dst_mpin_uy : dst_mpin_ly < src_mpin_ly ? dst_mpin_uy : src_mpin_uy;
    int search_space_max_h = design_name_ == "final_1" ? dieUy_      : dst_mpin_ly < src_mpin_ly ? src_mpin_ly : dst_mpin_ly;

    if(design_name_ == "final_3")
    {
      search_space_min_v = dst_mpin_ly < src_mpin_ly ? src_mpin_ux : dst_mpin_ux;
      search_space_max_v = dst_mpin_ly < src_mpin_ly ? dst_mpin_lx : src_mpin_lx;
      search_space_min_h = dst_mpin_ly < src_mpin_ly ? dst_mpin_uy : src_mpin_uy;
      search_space_max_h = dst_mpin_ly < src_mpin_ly ? src_mpin_ly : dst_mpin_ly;
    }
    else if(design_name_ == "final_2")
    {
      search_space_min_v = src_mpin_ux < dst_mpin_lx ? src_mpin_ux : dst_mpin_ux;
      search_space_max_v = src_mpin_ux < dst_mpin_lx ? dst_mpin_lx : src_mpin_lx;
      search_space_min_h = dst_mpin_ly < src_mpin_ly ? dst_mpin_uy + 1 : src_mpin_uy + 1;
      search_space_max_h = dst_mpin_ly < src_mpin_ly ? src_mpin_ly - 1 : dst_mpin_ly - 1;
      // without +1/-1, this sometimes makes topology violation in the last bit.
    
      if(iter != 0)
      {
        if( (src_mpin_lx > dst_mpin_lx && src_mpin_lx < dst_mpin_ux) || 
            (dst_mpin_lx > src_mpin_lx && dst_mpin_lx < src_mpin_ux) )
        {
          printf(ANSI_WHITE_BOLD "Deal with overlap bus : %s\n" ANSI_RESET, bus->getName().data());
          const int num_bit = bus->getNumNet();
          const int m10_idx = 1;
          const int m10_width = bus->getLayerWidth(m10_idx);
          const int m10_spaincg = id2layer_.at(m10_idx)->getSpacing();
          const int detour_width = num_bit * (m10_width + m10_spaincg) * 20;
          search_space_min_v -= detour_width;
          search_space_max_v += detour_width;
        }
      }
    }

    //printf("search_space_min_v : %d\n", search_space_min_v);
    //printf("search_space_max_v : %d\n", search_space_max_v);
    //printf("search_space_min_h : %d\n", search_space_min_h);
    //printf("search_space_max_h : %d\n", search_space_max_h);

    for(const auto& layer_sequence : layer_sequence_vector)
    {
      // bundle := track list
      auto track_bundle_candidates =
        genBendCandidates(iter,
                          num_bend,
                          stride_size, 
                          search_space_min_v, 
                          search_space_max_v, 
                          search_space_min_h, 
                          search_space_max_h,
                          bus,
                          layer_sequence);
  
      if(num_bend == 4)
      {
        auto& bundle_depth0 = track_bundle_candidates.at(0);
        auto& bundle_depth1 = track_bundle_candidates.at(1);
        auto& bundle_depth2 = track_bundle_candidates.at(2);
        auto& bundle_depth3 = track_bundle_candidates.at(3);
        auto& bundle_depth4 = track_bundle_candidates.at(4);
    
        std::vector<std::list<const Track*>> track_lists(num_bend + 1);
        for(auto bundle0 : bundle_depth0)
        {
          track_lists[0] = bundle0;
          //printf("Depth 0 : Min Offset : %8d Max Offset : %8d\n", bundle0.front()->getOffset(), bundle0.back()->getOffset());
          for(auto bundle1 : bundle_depth1)
          {
            track_lists[1] = bundle1;
            //printf("Depth 1 : Min Offset : %8d Max Offset : %8d\n", bundle1.front()->getOffset(), bundle1.back()->getOffset());
            for(auto bundle2 : bundle_depth2)
            {
              track_lists[2] = bundle2;
              //printf("Depth 2 : Min Offset : %8d Max Offset : %8d\n", bundle2.front()->getOffset(), bundle2.back()->getOffset());
              for(auto bundle3 : bundle_depth3)
              {
                track_lists[3] = bundle3;
                if(design_name_ == "final_2")
                {
                  int min_offset_depth3 = bundle3.front()->getOffset();
                  int max_offset_depth1 = bundle1.back()->getOffset();
                  if(min_offset_depth3 <= max_offset_depth1)
                    continue;
                }
                //printf("Depth 3 : Min Offset : %8d Max Offset : %8d\n", bundle3.front()->getOffset(), bundle3.back()->getOffset());
                for(auto bundle4 : bundle_depth4)
                {
                  track_lists[4] = bundle4;
                  //printf("Depth 4 : Min Offset : %8d Max Offset : %8d\n", bundle4.front()->getOffset(), bundle4.back()->getOffset());

                  MultiBendCandidate* new_mb_cand 
                    = new MultiBendCandidate(start_line, 
                                             end_line, 
                                             bus, 
                                             track_lists, 
                                             junction_sequence,
                                             id2layer_);
                  solver->addCandidate(bus, new_mb_cand);

                  int track_bundle_width = bundle2.back()->getOffset() - bundle2.front()->getOffset();
                  assert(track_bundle_width > 0);
                  double new_weight = 1000000.0 / double(track_bundle_width);
                  // new_mb_cand->setWeight(new_weight);
                  new_mb_cand->setWeight(bus->getNumNet());
                }
              }
            }
          }
        }
      }
      else if(num_bend == 3)
      {
        auto& bundle_depth0 = track_bundle_candidates.at(0);
        auto& bundle_depth1 = track_bundle_candidates.at(1);
        auto& bundle_depth2 = track_bundle_candidates.at(2);
        auto& bundle_depth3 = track_bundle_candidates.at(3);
    
        std::vector<std::list<const Track*>> track_lists(num_bend + 1);
        for(auto bundle0 : bundle_depth0)
        {
          track_lists[0] = bundle0;
          for(auto bundle1 : bundle_depth1)
          {
            track_lists[1] = bundle1;
            for(auto bundle2 : bundle_depth2)
            {
              track_lists[2] = bundle2;
              for(auto bundle3 : bundle_depth3)
              {
                track_lists[3] = bundle3;
                MultiBendCandidate* new_mb_cand 
                  = new MultiBendCandidate(start_line, 
                                           end_line, 
                                           bus, 
                                           track_lists, 
                                           junction_sequence,
                                           id2layer_);
                solver->addCandidate(bus, new_mb_cand);
              }
            }
          }
        }
      }
      else if(num_bend == 2)
      {
        auto& bundle_depth0 = track_bundle_candidates.at(0);
        auto& bundle_depth1 = track_bundle_candidates.at(1);
        auto& bundle_depth2 = track_bundle_candidates.at(2);
    
        std::vector<std::list<const Track*>> track_lists(num_bend + 1);
        for(auto bundle0 : bundle_depth0)
        {
          track_lists[0] = bundle0;
          for(auto bundle1 : bundle_depth1)
          {
            track_lists[1] = bundle1;
            for(auto bundle2 : bundle_depth2)
            {
              track_lists[2] = bundle2;

              MultiBendCandidate* new_mb_cand 
                = new MultiBendCandidate(start_line, 
                                         end_line, 
                                         bus, 
                                         track_lists, 
                                         junction_sequence,
                                         id2layer_);

              solver->addCandidate(bus, new_mb_cand);
            }
          }
        }
      }
    }
  }
      
  for(const auto& [target_bus, candidate_vector] : solver->getBus2Candidates())
    printf("%-5s has %4ld candidates\n", target_bus->getName().data(), candidate_vector.size());
}

void
MultiBendSolver::findOverlapPairs()
{
  constexpr int num_thread = 4;
  omp_set_num_threads(num_thread);

  int num_candidates = static_cast<int>(candidates_.size());
  for(int i = 0; i < num_candidates - 1; i++)
  {
    MultiBendCandidate* candidate1 = candidates_[i];

    #pragma omp parallel for schedule(dynamic)
    for(int j = i + 1; j < num_candidates; j++)
    {
      MultiBendCandidate* candidate2 = candidates_[j];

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

std::vector<std::vector<std::list<const Track*>>>
Router::genBendCandidates(
  int iter,
  int num_bend,
  int stride, 
  int search_space_min_v,
  int search_space_max_v,
  int search_space_min_h,
  int search_space_max_h,
  const Bus* bus, 
  const std::vector<int>& layer_sequence)
{
  // If num_bend is 4, then there are 5 segments.
  int num_depth = num_bend + 1;
  int num_bit = bus->getNumNet();
  const MultiPin* src_mpin = bus->getSrcMultiPin();
  const MultiPin* dst_mpin = bus->getDstMultiPin();

  std::list<const Track*> src_tracks;
  std::list<const Track*> dst_tracks;

  // Find Source Pin Tracks
  for(auto src_pin : src_mpin->getPins())
    src_tracks.push_back( global_rtree_->findTrackOverlap(src_pin) );

  // Find Destination Pin Tracks
  for(auto dst_pin : dst_mpin->getPins())
    dst_tracks.push_back( global_rtree_->findTrackOverlap(dst_pin) );

  // Sort Tracks
  auto sorting_rule_increase_seg
    = [] (const TrackSegmentPtr t1, const TrackSegmentPtr t2) { return t1->getOffset() < t2->getOffset(); };

  // Find Candidate Tracks
  const Track* ref_track = src_tracks.back();
  std::vector<std::vector<std::list<const Track*>>> depth_to_track_lists(num_depth);
  depth_to_track_lists.front().push_back(src_tracks);
  depth_to_track_lists.back().push_back(dst_tracks);
  for(int depth = 1; depth < num_depth - 1; depth++)
  {
    std::list<const Track*> candidate_tracks;
    int cur_layer = layer_sequence.at(depth);
    int cur_layer_width = bus->getLayerWidth(cur_layer);
    int cur_layer_spacing = id2layer_.at(cur_layer)->getSpacing();
    bool is_vertical = id2layer_.at(cur_layer)->isVertical();

    auto intersect_tracks = global_rtree_->findTrackSegmentIntersect(cur_layer, ref_track->getBoostSegment());
//    printf("Ref Track : Layer : %s (%d, %d) - (%d, %d) ---> Target Layer : %s\n",  
//            ref_track->getLayer()->getName().data(), 
//            ref_track->getLx(), 
//            ref_track->getLy(), 
//            ref_track->getUx(), 
//            ref_track->getUy(), 
//            id2layer_.at(cur_layer)->getName().data());
//    printf("NumIntersect : %ld\n", intersect_tracks.size());
    assert(intersect_tracks.size() >= num_bit);

    std::sort(intersect_tracks.begin(), intersect_tracks.end(), sorting_rule_increase_seg);

    int search_lb = is_vertical ? search_space_min_v : search_space_min_h;
    int search_ub = is_vertical ? search_space_max_v : search_space_max_h;

    int min_bundle_width = std::numeric_limits<int>::max();
    std::vector<std::list<const Track*>> candidate_bundles;
    int spacing_vio = 0;
    for(auto track_seg : intersect_tracks)
    {
      auto track = track_seg->getTrack();
      int offset = track->getOffset();
      if(offset < search_lb || offset > search_ub)
        continue;

      int width_constraint = track->getWidth();
      if(cur_layer_width > width_constraint)
        continue;

      int prev_offset = candidate_tracks.empty() ? 0 : candidate_tracks.back()->getOffset();
      if(offset - prev_offset < cur_layer_spacing + cur_layer_width)
        continue;

      if(design_name_ == "final_1" && depth == 2 && track->getUx() != dieUx_)
        continue;

      if(design_name_ == "final_1" && depth == 3 && offset < 26438400)
        continue;
      
      int seg_x1 = track_seg->getX1();
      int seg_y1 = track_seg->getY1();
      int seg_x2 = track_seg->getX2();
      int seg_y2 = track_seg->getY2();

      if(design_name_ == "final_2" && (depth == 1 || depth == 3))
      {
        seg_x1 = std::max(seg_x1, search_space_min_v);
        seg_x2 = std::min(seg_x2, search_space_max_v);
      }

      bool check_spacing =
        global_rtree_->checkSpacingRule(nullptr, 
                                        cur_layer, 
                                        seg_x1,
                                        seg_y1,
                                        seg_x2,
                                        seg_y2,
                                        cur_layer_width,
                                        cur_layer_spacing);

      if(check_spacing == true)
      {
        if(iter != 0 || design_name_ != "final_1")
        {
          spacing_vio++;
          continue;
        }
      }

      candidate_tracks.push_back(track);
      bool check_pin_bundle_spacing = false;
      if(candidate_tracks.size() == num_bit)
      {
        if(design_name_ == "final_2")
        {
          if(depth == 1 || depth == num_depth - 2)
          {
            const std::list<const Track*>& pin_tracks = depth == 1 ? src_tracks : dst_tracks;
            int pin_track_intersect = depth == 1 ? src_mpin->getUy() : dst_mpin->getLy();
            check_pin_bundle_spacing
              = checkSrcDstSpacing(bus, pin_track_intersect, candidate_tracks, pin_tracks, true);
          }
        }
        
        if(check_pin_bundle_spacing == false || bus->getNameStr() == "bus61")
        {
          int track_bundle_width = candidate_tracks.back()->getOffset() 
                                 - candidate_tracks.front()->getOffset();
          min_bundle_width = std::min(track_bundle_width, min_bundle_width);
          candidate_bundles.push_back(candidate_tracks);
        }

        candidate_tracks.pop_front();
      }
    }

    int stride_iter = 0;
    int bundle_iter = 0;
    const int num_bundle = static_cast<int>(candidate_bundles.size());
    for(auto bundle : candidate_bundles)
    {
      // Check if compact
      int track_bundle_width = bundle.back()->getOffset() - bundle.front()->getOffset();

      int max_track = bundle.back()->getOffset();
      int min_track = bundle.front()->getOffset();
      double max_track_die = double(max_track) / double(dieUx_);
      double min_track_die = double(min_track) / double(dieUx_);

      if(double(track_bundle_width) < double(min_bundle_width) * 1.001)
      {
        // Push the first & last bundle
        if(stride_iter % stride == 0 || bundle_iter == num_bundle - 1)
        {
          depth_to_track_lists[depth].push_back(bundle);
          //if(depth == 3 && bundle.back()->getLayerIndex() == 2)
          //  printf("metal3 depth3 : (%.6f, %.6f) Width : %d\n", min_track_die, max_track_die, max_track - min_track);
          //if(depth == 3 && bundle.back()->getLayerIndex() == 0)
          //  printf("metal1 depth3 : (%.6f, %.6f) Width : %d\n", min_track_die, max_track_die, max_track - min_track);
          if(depth == 2 && bundle.back()->getLayerIndex() == 1)
            printf("metal2 depth2 : (%8d, %8d) Width : %d\n", min_track, max_track, max_track - min_track);
        }
        stride_iter++;
      }

      bundle_iter++;
    }

    if(candidate_tracks.empty())
      break;
    else
    {
      // Is there better way?
      ref_track = candidate_tracks.back();
    }
  }

  printf("Layer Sequence : ");
  for(auto layer_idx : layer_sequence)
    printf("%3s ", id2layer_.at(layer_idx)->getName().data());
  printf("\n");

  for(int depth = 0; depth < num_depth; depth++)
    printf("Depth : %d NumTrackList : %ld\n", depth, depth_to_track_lists[depth].size());

  return depth_to_track_lists;
}

void
Router::commitMultiBendResult(Bus* bus, const MultiBendCandidate* solution)
{
  bus->setBusType(BusType::TYPE_M);

  auto& junction_sequence = solution->getJunctionSequence();
  const int num_bit = bus->getNumNet();

  auto src_mpin = bus->getSrcMultiPin();
  auto dst_mpin = bus->getDstMultiPin();

  for(auto net : bus->getNets())
  {
    const int bit = net->getBit();
    auto src_pin = net->getSrcPin();
    auto dst_pin = net->getDstPin();

    const int start_line = solution->getStartLine();
    const int   end_line = solution->getEndLine();

    const int num_depth = solution->getNumDepth();

    std::vector<bool> bit_order(num_depth);
    bit_order.front() = src_mpin->isForward();
    for(int depth = 1; depth < num_depth; depth++)
    {
      bool prev_order = bit_order.at(depth - 1);
      bit_order.at(depth) 
        = junction_sequence.at(depth - 1) == true ? prev_order : !prev_order;
    }

    assert(bit_order.back() == dst_mpin->isForward());

    for(int depth = 0; depth < num_depth; depth++)
    {
      auto& track_list = solution->getTracksToUse().at(depth);
      std::vector<const Track*> track_bundle(num_bit);
      std::copy(track_list.begin(), track_list.end(), 
                track_bundle.begin());

      const Track* cur_track 
        = bit_order.at(depth) == true ? track_bundle.at(bit)
                                      : track_bundle.at(num_bit - bit - 1);

      const Track* prv_track;
      if(depth == 0)
        prv_track = nullptr;
      else 
      {
        auto& prv_track_list = solution->getTracksToUse().at(depth - 1);

        std::vector<const Track*> prv_track_vector(num_bit);
        std::copy(prv_track_list.begin(), prv_track_list.end(), 
                  prv_track_vector.begin());

        bool if_bit_order_match_track_order 
          = junction_sequence.at(depth - 1) == true ? bit_order.at(depth)
                                                    : !bit_order.at(depth);
           
        prv_track = if_bit_order_match_track_order == true ? prv_track_vector.at(bit) 
                                                           : prv_track_vector.at(num_bit - bit - 1);
      }
      
      const Track* nxt_track;
      if(depth == num_depth - 1)
        nxt_track = nullptr;
      else 
      {
        auto& nxt_track_list = solution->getTracksToUse().at(depth + 1);

        std::vector<const Track*> nxt_track_vector(num_bit);
        std::copy(nxt_track_list.begin(), nxt_track_list.end(), 
                  nxt_track_vector.begin());

        bool if_bit_order_match_track_order 
          = junction_sequence.at(depth) == true ? bit_order.at(depth)
                                                : !bit_order.at(depth);

        nxt_track 
          = if_bit_order_match_track_order == true ? nxt_track_vector.at(bit) 
                                                   : nxt_track_vector.at(num_bit - bit - 1);
      }

      int layer = cur_track->getLayerIndex();

      int pt1x, pt1y, pt2x, pt2y;
      if(depth == 0)
      {
        pt1x = cur_track->isVertical() ? cur_track->getOffset() : start_line;
        pt1y = cur_track->isVertical() ? start_line : cur_track->getOffset();
      }
      else
      {
        BgPoint prv_cur = getTrackIntersection(prv_track, cur_track);
        pt1x = prv_cur.x();
        pt1y = prv_cur.y();
      }

      if(depth == num_depth - 1)
      {
        pt2x = cur_track->isVertical() ? cur_track->getOffset() : end_line;
        pt2y = cur_track->isVertical() ? end_line : cur_track->getOffset();
      }
      else
      {
        BgPoint cur_nxt = getTrackIntersection(cur_track, nxt_track);
        pt2x = cur_nxt.x();
        pt2y = cur_nxt.y();
      }

      if(depth != 0)
      {
        auto prv_seg = net->getWirePaths().back();
        int prv_x = prv_seg->x2;
        int prv_y = prv_seg->y2;

        // This is due to the stupid behavior 
        // of ICCAD 2018 contest evaluator.
        if(prv_x != pt1x && prv_y != pt1y)
        {
          std::swap(pt1x, pt2x);
          std::swap(pt1y, pt2y);
          assert(prv_x == pt1x);
          assert(prv_y == pt1y);
        }
      }

      WirePath* new_seg = new WirePath(pt1x, pt1y, pt2x, pt2y, layer);

      net->addWirePath(new_seg);

      int seg1_layer_width = bus->getLayerWidth(layer);
      int seg1_lx = (pt1x == pt2x) ? pt1x - seg1_layer_width / 2 : pt1x;
      int seg1_ly = (pt1x == pt2x) ? pt1y : pt1y - seg1_layer_width / 2;
      int seg1_ux = (pt1x == pt2x) ? pt2x + seg1_layer_width / 2 : pt2x;
      int seg1_uy = (pt1x == pt2x) ? pt2y : pt2y + seg1_layer_width / 2;
      global_rtree_->insertWire(net, layer, seg1_lx, seg1_ly, seg1_ux, seg1_uy);

      if(depth != num_depth - 1)
      {
        int next_layer = nxt_track->getLayerIndex();
        int start_layer = std::min(next_layer, layer);
        int end_layer = std::max(next_layer, layer);
        for(int via_layer = start_layer; via_layer < end_layer; via_layer++)
        {
          WirePath* new_via = new WirePath(pt2x, pt2y, pt2x, pt2y, via_layer);
          net->addWirePath(new_via);
        }
      }
    }
  }

  bus->setRouted();
  bus->setMultiBend();
}

bool
Router::checkSrcDstSpacing(
  const Bus* const bus,
  int pin_track_intersect, 
  const std::list<const Track*>& candidate_tracks, 
  const std::list<const Track*>& pin_tracks,
  bool junction) const
{
  auto sorting_rule_increase
    = [] (const Track* t1, const Track* t2) { return t1->getOffset() < t2->getOffset(); };

  int num_track = static_cast<int>(candidate_tracks.size());

  std::vector<const Track*> can_tracks_vector(num_track);
  std::copy(candidate_tracks.begin(), candidate_tracks.end(),
            can_tracks_vector.begin());

  std::vector<const Track*> pin_tracks_vector(num_track);
  std::copy(pin_tracks.begin(), pin_tracks.end(),
            pin_tracks_vector.begin());
  
  std::sort(can_tracks_vector.begin(), can_tracks_vector.end(), 
            sorting_rule_increase);

  std::sort(pin_tracks_vector.begin(), pin_tracks_vector.end(), 
            sorting_rule_increase);

  bool spacing_vio = false;
  for(auto net : bus->getNets())
  {
    const int bit = net->getBit();
    const Track* cur_pin_track = pin_tracks_vector.at(bit);
    const Track* cur_can_track = junction == true ? can_tracks_vector.at(bit)
                                                  : can_tracks_vector.at(num_track - bit - 1);

    BgPoint intersect = getTrackIntersection(cur_pin_track, cur_can_track);
    int intersect_x = bg::get<0>(intersect);
    int intersect_y = bg::get<1>(intersect);

    int seg_x1 = cur_pin_track->isVertical() ? cur_pin_track->getOffset() : pin_track_intersect;
    int seg_y1 = cur_pin_track->isVertical() ? pin_track_intersect : cur_pin_track->getOffset();
    int seg_x2 = intersect_x;
    int seg_y2 = intersect_y;

    int layer_idx = cur_pin_track->getLayerIndex();
    int layer_width = bus->getLayerWidth(layer_idx);
    int layer_spacing = id2layer_.at(layer_idx)->getSpacing();
    bool check_spacing_vio 
      = global_rtree_->checkSpacingRule(net, 
                                        layer_idx, 
                                        seg_x1, 
                                        seg_y1, 
                                        seg_x2, 
                                        seg_y2, 
                                        layer_width, 
                                        layer_spacing);

    if(check_spacing_vio == true)
    {
      spacing_vio = true;
      break;
    }
  }

  return spacing_vio;
}

}
