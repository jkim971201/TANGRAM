#ifndef LAYER_H
#define LAYER_H

#include <string>

namespace busroute
{

class Layer
{
  public:

    Layer(int index, const std::string& name, bool isV, int spacing)
      : index_(index), name_(name), isVertical_(isV), spacing_(spacing)
    {}

    int getIndex() const { return index_; }
    int getSpacing() const { return spacing_; }
    bool isVertical() const { return isVertical_; }
    std::string_view getName() const { return name_; }

  private:

    int index_;
    int spacing_;
    bool isVertical_;
    std::string name_;
};

}

#endif
