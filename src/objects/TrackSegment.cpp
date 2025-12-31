#include "Layer.h"
#include "Track.h"
#include "TrackSegment.h"

#include <cstdio>

namespace busroute
{

TrackSegment::TrackSegment(const BgSegment& segment, const Track* track)
  : segment_(segment), track_(track)
{
  length_ = isVertical() ? std::abs(getY2() - getY1()) : std::abs(getX2() - getX1());
}

int 
TrackSegment::getX1() const 
{ 
  return bg::get<0,0>(segment_); 
}

int 
TrackSegment::getY1() const 
{ 
  return bg::get<0,1>(segment_); 
}

int 
TrackSegment::getX2() const 
{ 
  return bg::get<1,0>(segment_); 
}

int 
TrackSegment::getY2() const 
{ 
  return bg::get<1,1>(segment_); 
}

int 
TrackSegment::getLayerIndex() const 
{ 
  return track_->getLayer()->getIndex(); 
}

int 
TrackSegment::getTrackWidth() const 
{ 
  return track_->getWidth(); 
}

int 
TrackSegment::getOffset() const 
{ 
  return track_->getOffset(); 
}

bool 
TrackSegment::isVertical() const 
{ 
  return track_->isVertical(); 
}

const Track* 
TrackSegment::getTrack() const 
{ 
  return track_; 
}

const Layer* 
TrackSegment::getLayer() const 
{ 
  return track_->getLayer(); 
}

const BgSegment& 
TrackSegment::getBoostSegment() const 
{ 
  return segment_; 
}

int 
TrackSegment::getLength() const 
{ 
  return length_; 
}

void 
TrackSegment::print() const
{
  printf("TrackSegment -- Layer : %d (%d, %d) - (%d, %d) Width : %d\n",
   getLayerIndex(),
   getX1(), getY1(), getX2(), getY2(), getTrackWidth());
}

}
