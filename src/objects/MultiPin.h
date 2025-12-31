#ifndef MULTIPIN_H
#define MULTIPIN_H

#include "BoostGeometry.h"
#include <vector>

namespace busroute
{

class Pin;
class Layer;

class MultiPin
{
  public:
  
    MultiPin(
      int lx, 
      int ly, 
      int ux, 
      int uy, 
      bool is_source, 
      const Layer* layer, 
      const std::vector<Pin*> pins);

    int getLx() const { return lx_; }
    int getLy() const { return ly_; }
    int getUx() const { return ux_; }
    int getUy() const { return uy_; }
    int getCx() const { return (lx_ + ux_) / 2; }
    int getCy() const { return (ly_ + uy_) / 2; }
    int getDx() const { return ux_ - lx_; }
    int getDy() const { return uy_ - ly_; }
    int getLayerIndex() const;

    const Layer* getLayer() const { return layer_; }
    const Layer* getLayer()       { return layer_; }

    bool isSource() const { return is_source_; }

    const std::vector<Pin*>& getPins() const { return pins_; }
          std::vector<Pin*>& getPins()       { return pins_; }

    BgBox getBoostBox() const { return BgBox(BgPoint(lx_, ly_), BgPoint(ux_, uy_)); }

    bool isForward() const { return is_forward_; }
    bool isReverse() const { return !is_forward_; }

    bool isVertical() const;

    void setForward() { is_forward_ = true; }
    void setReverse() { is_forward_ = false; }

  private:

    int lx_;
    int ly_;
    int ux_;
    int uy_;
    bool is_source_;
    bool is_forward_;

    const Layer* layer_;
    std::vector<Pin*> pins_;
};

}

#endif
