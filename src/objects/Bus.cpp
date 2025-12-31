#include "Net.h"
#include "Bus.h"

namespace busroute
{

Bus::Bus(int num_pin, const std::string& name) 
  : num_pin_      (num_pin), 
    name_         (name), 
    isAligned_    (false), 
    isRouted_     (false),
    isMultiBend_  (false),
    src_min_track_(nullptr),
    src_max_track_(nullptr),
    dst_min_track_(nullptr),
    dst_max_track_(nullptr),
    bus_type_     (BusType::TYPE_NONE)
{}

int 
Bus::getLSB() const 
{ 
  return nets_.front()->getBit(); 
}

int 
Bus::getMSB() const 
{ 
  return nets_.back()->getBit(); 
}

}
