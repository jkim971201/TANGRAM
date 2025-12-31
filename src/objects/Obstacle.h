#ifndef OBSTACLE_H
#define OBSTACLE_H

#include "BoostGeometry.h"

namespace busroute
{

class Obstacle
{
  public:

    Obstacle(int lx, int ly, int ux, int uy, const Layer* layer)
      : lx_(lx), ly_(ly), ux_(ux), uy_(uy), layer_(layer)
    {
      boost_box_ = BgBox(BgPoint(lx, ly), BgPoint(ux, uy));
    }

    int getLx() const { return lx_; }
    int getLy() const { return ly_; }
    int getUx() const { return ux_; }
    int getUy() const { return uy_; }

    int getLayerIndex() const;

    const Layer* getLayer() const { return layer_; }
    const Layer* getLayer()       { return layer_; }

    const BgBox& getBoostBox() const { return boost_box_; }

  private:

    int lx_;
    int ly_;
    int ux_;
    int uy_;

    const Layer* layer_;

    BgBox boost_box_;
};



}

#endif
