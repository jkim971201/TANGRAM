#ifndef ROUTER_H
#define ROUTER_H

#include <vector>
#include <string>
#include <string_view>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <list>

#include "BoostGeometry.h"
#include "objects/Pin.h"
#include "objects/MultiPin.h"
#include "objects/Net.h"
#include "objects/Bus.h"
#include "objects/Layer.h"
#include "objects/Obstacle.h"
#include "objects/Track.h"
#include "objects/TrackSegment.h"
#include "objects/WirePath.h"

namespace busroute
{

class Layer;
class Bus;
class Net;
class Pin;
class Track;
class Obstacle;
class MultiPin;
class WirePath;

// Ilp.h
class IlpSolver;
class IlpCandidate;

// MultiBend.h
class MultiBendSolver;
class MultiBendCandidate;

// RTree.h
class RTreeWrapper;
class TrackSegment;

struct Parameters 
{
  int num_thread = 4;
  int ilp_stride = 30;
  int max_ilp_iter = 1;
};

class Router
{
  public: 

    static Router* getRouter();

    void run(std::string_view file_name);

    // DataIO.cpp
    void readICCAD2018(std::string_view file_name);
    void writeLef(std::string_view file_name) const;
    void writeDef(std::string_view file_name, bool debug = false) const;
    void writeOutput(std::string_view file_name) const;
    void printInfo() const;

  private:

    int runtime_limit_;
    int alpha_;
    int beta_;
    int gamma_;
    int delta_;
    int epsilon_;

    int dieLx_;
    int dieLy_;
    int dieUx_;
    int dieUy_;

    std::string design_name_;

    std::vector<int> track_min_;
    std::vector<int> track_max_;

    // Hyper Parameter
    std::shared_ptr<Parameters> param_;

    // Objects
    std::vector<Layer*>    layers_;
    std::vector<Track*>    tracks_;
    std::vector<Bus*>      buses_;
    std::vector<Net*>      nets_;
    std::vector<Pin*>      pins_;
    std::vector<Obstacle*> obstacles_;

    // Hash Map
    std::unordered_map<int, const Layer*>              id2layer_;
    std::unordered_map<std::string_view, Net*>         name2Net_;
    std::unordered_map<std::string_view, const Layer*> name2Layer_;
    std::map<const Layer*, std::vector<const Track*>>  layer2TrackVector_;

    // RTree
    std::shared_ptr<RTreeWrapper> global_rtree_;

    // Router.cpp
    // For Singleton, we should make Constructor and Deconstructor as private
    Router();
    ~Router();
    void initializeRTree();
    int getViaCost() const;
    int getBotLayer() const { return 0; }
    int getTopLayer() const { return static_cast<int>(layers_.size() - 1); }
    std::vector<std::vector<Bus*>> genBusBatch(const std::vector<Bus*>& buses);
    void dbPreamble(); // Pre-process of database
    void genMultiPin();
    void sortTrackVectors();
    void findMinMaxTrack();
    void setHyperParameters();

    // Ilp.cpp
    int last_track_offset_;
    void ilpRoute(std::vector<Bus*>& buses);
    void ilpIter(int itr, const std::vector<Bus*>& bus_to_route);
    void initializeSolver(int ilp_iter, Bus* bus, IlpSolver* solver);
    void commitIlpResult(Bus* bus, const IlpCandidate* solution);
    std::vector<int> findBusTypeAndGetSearchLayers(Bus* bus);

    // Compression.cpp
    void compressIlpResult(std::unordered_map<Bus*, IlpCandidate*>& bus2sol);
    void compressIlpResultPacking(std::unordered_map<Bus*, IlpCandidate*>& bus2sol);

    std::pair<BgBox, IlpCandidate*>
    findIlpCandidatesNear(
      const IlpCandidate* target_solution,
      const BgBox& zshape_polygon_bbox,
      RTree<BgBox, IlpCandidate*>& rtree_polygons,
      bool upper_direction) const;

    int moveVerticalAsPossible(
      int original_cost,
      bool move_higher,
      const BgBox& old_box,
      IlpCandidate* target_candidate,
      IlpCandidate* closest_candidate,
      RTree<BgBox, IlpCandidate*>& rtree_polygons,
      std::unordered_map<IlpCandidate*, BgBox>& candidate2poly_bbox);

    // MultiBend.cpp
    void multiBendRoute();
    bool checkSrcDstSpacing(
      const Bus* const bus,
      int pin_track_intersect, 
      const std::list<const Track*>& candidate_tracks, 
      const std::list<const Track*>& pin_tracks,
      bool junction) const;

    void doMultiBendRouteIter(int iter, int stride_size, std::vector<Bus*>& bus_to_route);
    void generateMultiBendCandidates(int iter,
                                     int stride_size, 
                                     std::shared_ptr<MultiBendSolver> solver,
                                     std::vector<Bus*>& buses);

    void commitMultiBendResult(Bus* bus, const MultiBendCandidate* solution);

    std::vector<std::vector<std::list<const Track*>>> genBendCandidates(
      int iter,
      int num_bend,
      int stride, 
      int search_space_min_v,
      int search_space_max_v,
      int search_space_min_h,
      int search_space_max_h,
      const Bus* bus, 
      const std::vector<int>& layer_sequence);
};

}

#endif
