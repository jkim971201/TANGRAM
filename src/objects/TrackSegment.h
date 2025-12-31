#ifndef TRACK_SEGMENT_H
#define TRACK_SEGMENT_H

#include "BoostGeometry.h"

namespace busroute
{

class Layer;
class Track;

class TrackSegment
{
  public:

    TrackSegment() {}
    TrackSegment(const BgSegment& segment, const Track* track);

    int getX1() const;
    int getY1() const;
    int getX2() const;
    int getY2() const;
    int getLayerIndex() const;
    int getTrackWidth() const; 
    int getOffset() const;
    int getLength() const;

    bool isVertical() const;

    const Track* getTrack() const; 
    const Layer* getLayer() const; 
    const BgSegment& getBoostSegment() const;

    void print() const;

  private:

    int length_;
    BgSegment segment_;
    const Track* track_;
};

}

#endif
