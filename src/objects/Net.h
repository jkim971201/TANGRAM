#ifndef NET_H
#define NET_H

#include <string>
#include <vector>

namespace busroute
{

class Pin;
class Bus;
class WirePath;

class Net
{
  public:

    Net(int bit, const std::string& name, Bus* bus)
      : bit_     (bit), 
        name_    (name), 
        bus_     (bus), 
        isRouted_(false)
    {}

    int getBit() const { return bit_; }
    std::string_view getName() const { return name_; }

    bool isRouted() const { return isRouted_; }

          Bus* getBus()       { return bus_; }
    const Bus* getBus() const { return bus_; }

          std::vector<Pin*>& getPins()       { return pins_; }
    const std::vector<Pin*>& getPins() const { return pins_; }

    const Pin* getSrcPin() const { return pin_src_; }
          Pin* getSrcPin()       { return pin_src_; }

    const Pin* getDstPin() const { return pin_dst_; }
          Pin* getDstPin()       { return pin_dst_; }

          std::vector<WirePath*>& getWirePaths()       { return paths_; }
    const std::vector<WirePath*>& getWirePaths() const { return paths_; }

    void setRouted() { isRouted_ = true; }
    void setUnRouted() { isRouted_ = false; }
    void addPin(Pin* pin) { pins_.push_back(pin); }
    void addWirePath(WirePath* s) { paths_.push_back(s); }
    void clearWirePath() { paths_.clear(); }

    void setSrcPin(Pin* pin) { pin_src_ = pin; }
    void setDstPin(Pin* pin) { pin_dst_ = pin; }

  private:

    int bit_;
    std::string name_;
    std::vector<Pin*> pins_;
    std::vector<WirePath*> paths_;
    Bus* bus_;

    bool isRouted_;

    Pin* pin_src_;
    Pin* pin_dst_;
};

}

#endif
