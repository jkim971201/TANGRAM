#include "Layer.h"
#include "Obstacle.h"

namespace busroute
{

int 
Obstacle::getLayerIndex() const 
{ 
  return layer_->getIndex(); 
}

}
