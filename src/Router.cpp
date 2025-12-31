#include "Router.h"
#include "RTree.h"
#include "Util.h"

#include <limits>
#include <algorithm>
#include <queue>

namespace busroute
{

Router::Router() {}
Router::~Router() {}

int
Router::getViaCost() const
{
  int die_width  = dieUx_ - dieLx_;
  int die_height = dieUy_ - dieLy_;
  return (die_width + die_height) * 10 / 1000;
}

void
Router::run(std::string_view file_name)
{
  // Step #1. Initialization
  auto t1 = captureTime();

  readICCAD2018(file_name);

  double rt1 = evalTime(t1);
  printf("1. readICCAD2018 finished (takes %4.1f seconds)\n", rt1);

  auto t2 = captureTime();

  dbPreamble(); // Pre-process of database
  double rt2 = evalTime(t2);
  printf("2. dbPreamble    finished (takes %4.1f seconds)\n", rt2);

  printInfo();

  // Step #2. ILP Routing
  ilpRoute(buses_);

  // Step #3. MultiBend Routing
  multiBendRoute();
}

void
Router::dbPreamble()
{
  genMultiPin();

  sortTrackVectors();

  initializeRTree();

  findMinMaxTrack();

  setHyperParameters();
}

void
Router::genMultiPin()
{
  auto genMultiPinBus = [&] (Bus* bus, bool is_src)
  {
    int mpin_lx = std::numeric_limits<int>::max();
    int mpin_ly = std::numeric_limits<int>::max();
    int mpin_ux = std::numeric_limits<int>::min();
    int mpin_uy = std::numeric_limits<int>::min();

    std::vector<Pin*> pins;
    // Assume every pin has same layer if belongs to same bus.
    const Layer* layer = is_src ? bus->getNets()[0]->getSrcPin()->getLayer()
                                : bus->getNets()[0]->getDstPin()->getLayer();

    for(Net* net : bus->getNets())
    {
      Pin* pin = is_src ? net->getSrcPin() : net->getDstPin();
      pins.push_back(pin);

      int pin_lx = pin->getLx();
      int pin_ly = pin->getLy();
      int pin_ux = pin->getUx();
      int pin_uy = pin->getUy();

      mpin_lx = std::min(pin_lx, mpin_lx);
      mpin_ly = std::min(pin_ly, mpin_ly);
      mpin_ux = std::max(pin_ux, mpin_ux);
      mpin_uy = std::max(pin_uy, mpin_uy);
    }

    if(layer->isVertical())
    {
      std::sort(pins.begin(), pins.end(), 
                [&] (const Pin* p1, const Pin* p2) { return p1->getCx() < p2->getCx(); } );
    }
    else
    {
      std::sort(pins.begin(), pins.end(),
                [&] (const Pin* p1, const Pin* p2) { return p1->getCy() < p2->getCy(); } );
    }

    MultiPin* new_mpin = 
      new MultiPin(mpin_lx, mpin_ly, mpin_ux, mpin_uy, is_src, layer, pins);

    if(is_src)
      bus->setSrcMultiPin(new_mpin);
    else
      bus->setDstMultiPin(new_mpin);
  };

  // Gen Source MultiPin
  std::for_each(buses_.begin(), buses_.end(), 
                [&] (Bus* bus) { genMultiPinBus(bus, true); });

  // Gen Destination MultiPin
  std::for_each(buses_.begin(), buses_.end(), 
                [&] (Bus* bus) { genMultiPinBus(bus, false); });

  // Check Direction Align
  for(auto bus : buses_)
  {
    MultiPin* mp_src = bus->getSrcMultiPin();
    MultiPin* mp_dst = bus->getDstMultiPin();

    auto src_pins = mp_src->getPins();
    auto dst_pins = mp_dst->getPins();

    if(src_pins.size() == 0)
    {
      mp_src->setForward();
      mp_dst->setForward();
    }
    else
    {
      // NOTE : Assume the first bit is always 0.
      if(src_pins[0]->getNet()->getBit() == 0)
        mp_src->setForward();
      else
        mp_src->setReverse();

      if(dst_pins[0]->getNet()->getBit() == 0)
        mp_dst->setForward();
      else
        mp_dst->setReverse();
    }

    if(mp_src->isForward() && mp_dst->isForward())
      bus->setAligned(true);
    else if(mp_src->isReverse() && mp_dst->isReverse())
      bus->setAligned(true);
    else
      bus->setAligned(false);
  }
}

void
Router::sortTrackVectors()
{
  // Sort tracks in ascending order
  for(auto& [layer, track_vector] : layer2TrackVector_)
  {
    if(layer->isVertical())
    {
      auto sort_rule 
        = [&] (const Track* t1, const Track* t2) { return t1->getLx() < t2->getLx(); };
      std::sort(track_vector.begin(), track_vector.end(), sort_rule);
    }
    else
    {
      auto sort_rule 
        = [&] (const Track* t1, const Track* t2) { return t1->getLy() < t2->getLy(); };
      std::sort(track_vector.begin(), track_vector.end(), sort_rule);
    }
  }
}

void
Router::findMinMaxTrack()
{
  // Register min/max tracks for both src and dst
  for(auto& bus : buses_)
  {
    const int lsb = bus->getLSB();
    const int msb = bus->getMSB();

    const Pin* src_min_pin = bus->getNets()[lsb]->getSrcPin();
    const Pin* src_max_pin = bus->getNets()[msb]->getSrcPin();
    const Pin* dst_min_pin = bus->getNets()[lsb]->getDstPin();
    const Pin* dst_max_pin = bus->getNets()[msb]->getDstPin();

    const Track* src_min_track = global_rtree_->findTrackOverlap(src_min_pin);
    const Track* src_max_track = global_rtree_->findTrackOverlap(src_max_pin);
    const Track* dst_min_track = global_rtree_->findTrackOverlap(dst_min_pin);
    const Track* dst_max_track = global_rtree_->findTrackOverlap(dst_max_pin);

    if(src_min_track->getOffset() > src_max_track->getOffset())
      std::swap(src_min_track, src_max_track);
    if(dst_min_track->getOffset() > dst_max_track->getOffset())
      std::swap(dst_min_track, dst_max_track);

    assert(src_min_track->getOffset() < src_max_track->getOffset());
    assert(dst_min_track->getOffset() < dst_max_track->getOffset());

    bus->setSrcMinTrack(src_min_track);
    bus->setSrcMaxTrack(src_max_track);
    bus->setDstMinTrack(dst_min_track);
    bus->setDstMaxTrack(dst_max_track);
  }
}

void
Router::initializeRTree()
{
  // 1. Create RTrees
  int num_layer = static_cast<int>(layers_.size());
  global_rtree_ = std::make_shared<RTreeWrapper>(num_layer);

  // 2. Insert Tracks
  for(auto track : tracks_)
    global_rtree_->insertTrack(track);

  // 3. Insert Blockage 
  for(auto obs : obstacles_)
  {
    // Insert BBox of this Blockage
    global_rtree_->insertObstacle(obs);
  }

  // 4. Insert Metal Segments of Pins
  for(auto pin : pins_)
  {
    Net* net = pin->getNet();
    int layer = pin->getLayer()->getIndex();
    int lx = pin->getLx();
    int ly = pin->getLy();
    int ux = pin->getUx();
    int uy = pin->getUy();
    global_rtree_->insertWire(net, layer, lx, ly, ux, uy);
  }
}

std::vector<std::vector<Bus*>>
Router::genBusBatch(const std::vector<Bus*>& buses)
{
  auto cmp = [] (const Bus* b1, const Bus* b2) { return b1->getBoxArea() < b2->getBoxArea(); };

  std::vector<std::vector<Bus*>> batches;
  std::priority_queue<Bus*, std::vector<Bus*>, decltype(cmp)> bus_queue(cmp);

  // 1. Set Boundary
  auto checkOverlap = [&] (const Bus* b1, const Bus* b2, int margin)
  {
    int x_min1 = b1->getLx();
    int x_max1 = b1->getUx();
    int y_min1 = b1->getLy();
    int y_max1 = b1->getUy();

    int x_min2 = b2->getLx();
    int x_max2 = b2->getUx();
    int y_min2 = b2->getLy();
    int y_max2 = b2->getUy();

    if(x_min2 > x_max1 + margin) return false;
    if(x_max2 < x_min1 + margin) return false;
    if(y_min2 > y_max1 + margin) return false;
    if(y_max2 < y_min1 + margin) return false;

    return true;
  };

  auto updateBoundary = [&] (Bus* bus)
  {
    int bus_lx = std::numeric_limits<int>::max();
    int bus_ly = std::numeric_limits<int>::max();
    int bus_ux = std::numeric_limits<int>::min();
    int bus_uy = std::numeric_limits<int>::min();

    const auto& nets = bus->getNets();
    for(const auto net : nets)
    {
      const auto& pins = net->getPins();
      for(const auto pin : pins)
      {
        int pin_lx = pin->getLx();
        int pin_ly = pin->getLy();
        int pin_ux = pin->getUx();
        int pin_uy = pin->getUy();

        bus_lx = std::min(pin_lx, bus_lx);
        bus_ly = std::min(pin_ly, bus_ly);
        bus_ux = std::max(pin_ux, bus_ux);
        bus_uy = std::max(pin_uy, bus_uy);
      }
    }

    bus->setLx(bus_lx);
    bus->setLy(bus_ly);
    bus->setUx(bus_ux);
    bus->setUy(bus_uy);
  };

  std::for_each(buses.begin(), buses.end(), updateBoundary);

  // 2. Gen Batch
  for(auto& bus : buses)
    bus_queue.push(bus);

  while(!bus_queue.empty())
  {
    bool detect_overlap = true; // should be initialized as true
    Bus* bus_ptr = bus_queue.top();
    bus_queue.pop();
  
    // This loop does not run in the first iteration
    for(auto& batch : batches)
    {
      detect_overlap = false;
      for(auto& bus_ptr_batch : batch)
      {
        // bus_ptr_batch is a bus_ptr in this batch
        if(checkOverlap(bus_ptr, bus_ptr_batch, 0))
        {
          detect_overlap = true;
          break;
        }
      }

      if(!detect_overlap)
      {
        batch.push_back(bus_ptr);
        break;
      }
    }

    // This is why detect_overlap should be initialized as true
    if(detect_overlap)
    {
      // Current Bus make conflict with all the batches.
      // -> We should make new batch for this bus.
      std::vector<Bus*> new_batch;
      new_batch.push_back(bus_ptr);
      batches.push_back(new_batch);
    }
  }

  return batches;
}

void
Router::setHyperParameters()
{
  param_ = std::make_shared<Parameters>();

  // Default 
  // num_thread   = 4
  // ilp_stride   = 30
  // max_ilp_iter = 1
  if(design_name_ == "beta_1")
    param_->ilp_stride = 35;
  else if(design_name_ == "beta_3" || design_name_ == "beta_4")
  {
    param_->ilp_stride = 20;
    param_->max_ilp_iter = 10;
  }
  else if(design_name_ == "final_2")
    param_->ilp_stride = 25;
  // How to set stride?
  // 30 is okay for beta_1, beta_2
  // 25 is okay for final_2 (30 is not okay)
}

}
