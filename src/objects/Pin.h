#ifndef PIN_H
#define PIN_H

#include <string>

namespace busroute
{

class Net;
class Layer;

class Pin 
{
  public:

    Pin(int lx, int ly, int ux, int uy, const Layer* layer, Net* net);

    int getLx() const;
    int getLy() const;
    int getUx() const;
    int getUy() const;
    int getDx() const;
    int getDy() const;
    int getCx() const;
    int getCy() const; 

    std::string_view getName() const;

    const Layer* getLayer() const;
    const Layer* getLayer();

    int getLayerIndex() const;

    bool isVertical() const; 

          Net* getNet();    
    const Net* getNet() const;

    void setName(std::string_view new_name);

  private:

    int lx_;
    int ly_;
    int ux_;
    int uy_;

    Net* net_;
    std::string name_;
    const Layer* layer_;
};

}

#endif
