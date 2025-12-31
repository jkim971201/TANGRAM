#include "Layer.h"
#include "MultiPin.h"

namespace busroute
{

MultiPin::MultiPin(
  int lx, 
  int ly, 
  int ux, 
  int uy, 
  bool is_source, 
  const Layer* layer, 
  const std::vector<Pin*> pins)
    : lx_       (lx), 
      ly_       (ly), 
      ux_       (ux), 
      uy_       (uy), 
      layer_    (layer),
      pins_     (pins),
      is_source_(is_source)
{}

int 
MultiPin::getLayerIndex() const 
{ 
  return layer_->getIndex(); 
}


bool 
MultiPin::isVertical() const 
{ 
  return layer_->isVertical(); 
}

}
