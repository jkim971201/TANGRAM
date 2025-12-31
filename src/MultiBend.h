#ifndef MULTI_BEND_H
#define MULTI_BEND_H

#include <list>
#include <vector>
#include <unordered_map>

#include "Router.h"
#include "BoostGeometry.h"
#include "Ilp.h"

namespace busroute
{

class MultiBendCandidate
{
  public:

    MultiBendCandidate(
      int start_line,
      int end_line,
      Bus* bus, 
      std::vector<std::list<const Track*>> track_lists,
      std::vector<bool>& junction_sequence,
      const std::unordered_map<int, const Layer*>& id2layer);

    // Setters
    void setWeight(double val) { weight_ = val; }

    // Getters
    int getNumBend() const { return num_bend_; }
    int getNumDepth() const { return num_depth_; }

    int getStartLine() const { return start_line_; }
    int getEndLine() const { return end_line_; }

    const std::vector<std::list<const Track*>>& getTracksToUse() const { return tracks_to_use_; }

    double getWeight() const { return weight_; }

    const Bus* const getBus() const { return bus_; }
          Bus*       getBus()       { return bus_; }

    const std::vector<IlpPolygon>& getPolygons()       { return polygons_; }
    const std::vector<IlpPolygon>& getPolygons() const { return polygons_; }

    bool checkOverlap(const MultiBendCandidate* cand);
    
    const std::vector<bool>& getJunctionSequence() const { return junction_sequence_; }

  private:

    Bus* bus_;

    int num_depth_;
    int num_bend_;
    double weight_;
    std::vector<IlpPolygon> polygons_;
    std::vector<bool> junction_sequence_;
    std::vector<std::list<const Track*>> tracks_to_use_;

    int start_line_;
    int end_line_;
};

class MultiBendSolver
{
  public:

    MultiBendSolver(
      const std::vector<Bus*>& buses, 
      std::shared_ptr<RTreeWrapper> rtree,
      std::unordered_map<int, const Layer*>& id2layer)
      : buses_(buses), rtree_(rtree), id2layer_(id2layer) {}

    void printCandidates(std::unordered_map<Bus*, MultiBendCandidate*>& bus2sol) const;

    std::unordered_map<Bus*, MultiBendCandidate*> solve();

    void findOverlapPairs();

    void addCandidate(Bus* bus, MultiBendCandidate* cand) 
    { 
      candidates_.push_back(cand);
      bus2candidates_[bus].push_back(cand); 
    }

    std::unordered_map<Bus*, std::vector<MultiBendCandidate*>> getBus2Candidates() { return bus2candidates_; }

  private:

    // RTree is required to avoid obstacle in candidate generation.
    std::shared_ptr<RTreeWrapper> rtree_;

    std::unordered_map<int, const Layer*> id2layer_;

    std::vector<Bus*> buses_;
 
    std::vector<MultiBendCandidate*> candidates_;
    std::unordered_map<Bus*, std::vector<MultiBendCandidate*>> bus2candidates_;
    std::vector<std::pair<MultiBendCandidate*, MultiBendCandidate*>> overlap_pairs_;
};

}

#endif
