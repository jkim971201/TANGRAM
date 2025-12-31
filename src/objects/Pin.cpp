#include "Pin.h"
#include "Layer.h"

namespace busroute
{

Pin::Pin(
  int lx, 
  int ly, 
  int ux, 
  int uy, 
  const Layer* layer, 
  Net* net)
  : lx_   (lx), 
    ly_   (ly), 
    ux_   (ux), 
    uy_   (uy), 
    layer_(layer), 
    net_  (net)
{}

int 
Pin::getLx() const 
{ 
  return lx_; 
}

int 
Pin::getLy() const 
{ 
  return ly_; 
}

int 
Pin::getUx() const 
{ 
  return ux_; 
}

int 
Pin::getUy() const 
{ 
  return uy_; 
}

int 
Pin::getDx() const 
{ 
  return ux_ - lx_; 
}

int 
Pin::getDy() const 
{ 
  return uy_ - ly_; 
}

int 
Pin::getCx() const 
{ 
  return (lx_ + ux_) / 2; 
}

int 
Pin::getCy() const 
{ 
  return (ly_ + uy_) / 2; 
}


std::string_view 
Pin::getName() const 
{ 
  return name_; 
}

const Layer* 
Pin::getLayer() const 
{ 
  return layer_; 
}

const Layer* 
Pin::getLayer()       
{ 
  return layer_; 
}

int 
Pin::getLayerIndex() const 
{ 
  return layer_->getIndex(); 
}

bool 
Pin::isVertical() const 
{ 
  return layer_->isVertical(); 
}

Net* 
Pin::getNet()       
{ 
  return net_; 
}

const Net* 
Pin::getNet() const 
{ 
  return net_; 
}

void 
Pin::setName(std::string_view new_name) 
{ 
  name_ = new_name; 
}

}
