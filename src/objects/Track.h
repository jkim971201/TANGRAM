#ifndef TRACK_H
#define TRACK_H

#include "Layer.h"
#include "BoostGeometry.h"

namespace busroute
{

class Track
{
  public:

    Track(int lx, int ly, int ux, int uy, int width, const Layer* layer)
      : lx_(lx), ly_(ly), ux_(ux), uy_(uy), width_(width), layer_(layer)
    {
      if(lx > ux) std::swap(lx, ux);
      if(ly > uy) std::swap(ly, uy);
    }

    int getOffset() const { return isVertical() ? lx_ : ly_; }

    int getLx() const { return lx_; }
    int getLy() const { return ly_; }
    int getUx() const { return ux_; }
    int getUy() const { return uy_; }
    int getWidth() const { return width_; }

    int getLayerIndex() const { return layer_->getIndex(); }

    const Layer* getLayer() const { return layer_; }
    const Layer* getLayer()       { return layer_; }

    BgSegment getBoostSegment() const 
    { 
      return BgSegment(BgPoint(lx_, ly_), BgPoint(ux_, uy_));
    }

    bool isVertical() const { return layer_->isVertical(); }

    void setLx(int val) { lx_ = val; }
    void setLy(int val) { ly_ = val; }
    void setUx(int val) { ux_ = val; }
    void setUy(int val) { uy_ = val; }

  private:

    int lx_;
    int ly_;
    int ux_;
    int uy_;
    int width_;

    const Layer* layer_;
};

}

#endif
