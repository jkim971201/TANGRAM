#ifndef ILP_H
#define ILP_H

#include <list>
#include <vector>
#include <unordered_map>

#include "Router.h"
#include "BoostGeometry.h"

namespace busroute
{

struct IlpPolygon
{
  int layer;
  BgPolygon polygon; // boost polygon

  bool is_via = false;
  bool is_src = false;
  bool is_dst = false;
  bool is_cshape = false;
  bool is_zshape = false; // Z-Shape Polygon

  IlpPolygon(int _layer, 
             BgPoint& p1, 
             BgPoint& p2, 
             BgPoint& p3, 
             BgPoint& p4)
    : layer(_layer)
  {
    bg::append(polygon.outer(), p1);
    bg::append(polygon.outer(), p2);
    bg::append(polygon.outer(), p3);
    bg::append(polygon.outer(), p4);
    bg::append(polygon.outer(), p1);
  }
};

class IlpCandidate
{
  public:

    // Constructor for L-Shape Routing Candidate
    IlpCandidate(Bus* bus, 
                 int start_line, 
                 int end_line)
      : bus_(bus), 
        start_line_(start_line), 
        end_line_(end_line),
        is_cshape_(false),
        is_zshape_(false),
        is_lshape_(true),
        is_reverse_junction_(false),
        weight_(1.0)
    {}

    // Constructor for Z-Shape or C-Shape Routing Candidate
    IlpCandidate(Bus* bus, 
                 int start_line, 
                 int end_line, 
                 std::list<const Track*> zshape_tracks)
      : bus_(bus), 
        start_line_(start_line), 
        end_line_(end_line), 
        zshape_tracks_(zshape_tracks),
        is_cshape_(false),
        is_zshape_(false),
        is_lshape_(false),
        is_reverse_junction_(false),
        weight_(1.0)
    {}

    const std::vector<IlpPolygon>& getPolygons()       { return polygons_; }
    const std::vector<IlpPolygon>& getPolygons() const { return polygons_; }

    bool checkOverlap(const IlpCandidate* other_candidate);

    bool isCShape() const { return is_cshape_; }
    bool isZShape() const { return is_zshape_; }
    bool isLShape() const { return is_lshape_; }
    bool isReverse() const { return is_reverse_junction_; }

    double getWeight() const { return weight_; }

    const Bus* const getBus() const { return bus_; }
          Bus*       getBus()       { return bus_; }

    const std::list<const Track*>& getZTracks() const { return zshape_tracks_; }
   
    int getStartLine() const { return start_line_; }
    int getEndLine() const { return end_line_; }

    const Track* getSrcMinTrack() const { return src_min_track_; }
    const Track* getSrcMaxTrack() const { return src_max_track_; }
    const Track* getDstMinTrack() const { return dst_min_track_; }
    const Track* getDstMaxTrack() const { return dst_max_track_; }

    std::vector<BgPolygon> getBgPolygon(int target_layer) const;

    // Setters
    void setWeight(double val) { weight_ = val; }
    void setCShape(bool val) { is_cshape_ = val; }
    void setZShape(bool val) { is_zshape_ = val; }
    void setLShape(bool val) { is_lshape_ = val; }
    void setReverse() { is_reverse_junction_ = true; }

    void addPolygon(IlpPolygon& polygon) { polygons_.push_back(polygon); }

    void setZTracks(std::list<const Track*> tracks) { zshape_tracks_ = tracks; }

  private:

    int start_line_;
    int end_line_;

    bool is_cshape_;
    bool is_zshape_;
    bool is_lshape_;
    bool is_reverse_junction_; // This is only for Z-Shape.

    Bus* bus_;

    const Track* src_min_track_;
    const Track* src_max_track_;
    const Track* dst_min_track_;
    const Track* dst_max_track_;

    std::list<const Track*> zshape_tracks_;
    std::vector<IlpPolygon> polygons_;

    double weight_;
};

class IlpSolver
{
  public:

    IlpSolver(const std::vector<Bus*>& buses, 
              std::shared_ptr<RTreeWrapper> rtree,
              std::unordered_map<int, const Layer*>& id2layer)
      : buses_    (buses), 
        rtree_    (rtree), 
        id2layer_ (id2layer)
    {}

    std::unordered_map<Bus*, IlpCandidate*> solve();

    void findOverlapPairs();

    void genLShapeCandidate(int stride_size, int search_lb, int search_ub, Bus* bus);

    void genZShapeCandidate(int stride_size, int search_lb, int search_ub,
                            Bus* bus, const std::map<int, std::vector<const Track*>>& l2tracks);

    void genCShapeCandidate(int stride_size, int search_lb, int search_ub, 
                            Bus* bus, const std::map<int, std::vector<const Track*>>& l2tracks);


    // For Debug
    void printCandidates() const;
    void printWarnMessage() const;

  private:

    // RTree is required to avoid obstacle in candidate generation.
    std::shared_ptr<RTreeWrapper> rtree_;

    std::unordered_map<int, const Layer*> id2layer_;

    std::vector<Bus*> buses_;
 
    std::vector<IlpCandidate*> candidates_;
    std::unordered_map<Bus*, std::vector<IlpCandidate*>> bus2candidates_;
    std::vector<std::pair<IlpCandidate*, IlpCandidate*>> overlap_pairs_;

    IlpCandidate* makeLShapeCandidate(
      Bus* bus, 
      int start_line,
      int end_line);

    std::vector<IlpCandidate*> makeZShapeCandidate(
      Bus* bus, 
      int start_line,
      int end_line,
      std::list<const Track*>& zshape_tracks,
      bool force_reverse);

    std::vector<IlpCandidate*> makeCShapeCandidate(
      Bus* bus, 
      int start_line,
      int end_line,
      std::list<const Track*>& zshape_tracks);
};

}

#endif
