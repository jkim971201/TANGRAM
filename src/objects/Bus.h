#ifndef BUS_H
#define BUS_H

#include <string>
#include <vector>

namespace busroute
{

class Net;
class Track;
class MultiPin;

enum BusType
{
  TYPE_L, // L-Type
  TYPE_Z, // Z-Type
  TYPE_C, // C-Type
  TYPE_M, // Multi-bend
  TYPE_NONE
};

class Bus
{
  public:

    Bus(int num_pin, const std::string& name);

    // Setters
    int getLSB() const;
    int getMSB() const;

    int getLx() const { return lx_; }
    int getLy() const { return ly_; }
    int getUx() const { return ux_; }
    int getUy() const { return uy_; }

    int64_t getBoxArea() const { return (ux_ - lx_) * (uy_ - ly_); }

    int getNumPin() const { return num_pin_; }
    int getNumNet() const { return static_cast<int>(nets_.size()); }

    std::string_view getName() const { return name_; }
    std::string getNameStr() const { return std::string(name_); }

    const std::vector<Net*>& getNets() const { return nets_; }
          std::vector<Net*>& getNets()       { return nets_; }

    int getLayerWidth(int l) const { return layer_width_.at(l); }
    const std::vector<int>& getWidthList() const { return layer_width_; }

    const MultiPin* getSrcMultiPin() const { return srcMPin_; }
          MultiPin* getSrcMultiPin()       { return srcMPin_; }

    const MultiPin* getDstMultiPin() const { return dstMPin_; }
          MultiPin* getDstMultiPin()       { return dstMPin_; }

    bool isAligned() const { return isAligned_; }
    bool isRouted() const { return isRouted_; }
    bool isMultiBend() const { return isMultiBend_; }

    const Track* getSrcMinTrack() const { return src_min_track_; }
    const Track* getSrcMaxTrack() const { return src_max_track_; }
    const Track* getDstMinTrack() const { return dst_min_track_; }
    const Track* getDstMaxTrack() const { return dst_max_track_; }

    BusType getBusType() const { return bus_type_; }

    // Setters
    void setLx(int lx) { lx_ = lx; }
    void setLy(int ly) { ly_ = ly; }
    void setUx(int ux) { ux_ = ux; }
    void setUy(int uy) { uy_ = uy; }

    void setSrcMultiPin(MultiPin* src) { srcMPin_ = src; }
    void setDstMultiPin(MultiPin* dst) { dstMPin_ = dst; }

    void setAligned(bool val) { isAligned_ = val; }
    void setRouted() { isRouted_ = true; }
    void setMultiBend() { isMultiBend_ = true; }

    void addNet(Net* net) { nets_.push_back(net); }
    void addWidth(int width) { layer_width_.push_back(width); }

    void setSrcMinTrack(const Track* t) { src_min_track_ = t; }
    void setSrcMaxTrack(const Track* t) { src_max_track_ = t; }
    void setDstMinTrack(const Track* t) { dst_min_track_ = t; }
    void setDstMaxTrack(const Track* t) { dst_max_track_ = t; }

    void setBusType(BusType type) { bus_type_ = type; }

  private:

    int num_pin_;
    std::string name_;
    std::vector<Net*> nets_;
    std::vector<int> layer_width_;

    MultiPin* srcMPin_;
    MultiPin* dstMPin_;

    int lx_;
    int ly_;
    int ux_;
    int uy_;

    bool isAligned_;
    bool isRouted_;
    bool isMultiBend_;

    const Track* src_min_track_;
    const Track* src_max_track_;
    const Track* dst_min_track_;
    const Track* dst_max_track_;

    BusType bus_type_;
};

}

#endif
