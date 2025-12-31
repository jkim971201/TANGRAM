#include <iostream>
#include <fstream>
#include <cassert>
#include <cstdio>
#include <algorithm>

#include "Router.h"

namespace busroute
{

inline std::vector<std::string>
tokenize(std::string_view line, std::string_view dels)
{
  std::string token;
  std::vector<std::string> tokens;

  for(auto itr = line.begin(); itr < line.end(); itr++)
  {
    bool is_del = dels.find(*itr) != std::string_view::npos;
    if(is_del || std::isspace(*itr))
    {
      if(!token.empty())
      {
        tokens.push_back(std::move(token));
        token.clear();
      }
    }
    else
      token.push_back(*itr);
  }

  if(!token.empty()) 
    tokens.push_back(std::move(token));

  // No need to move?
  // -> Return Value Optimization
  return tokens;
}

// Singleton Design Pattern
Router* Router::getRouter()
{
  static Router router;
  return &router;
}

void
Router::readICCAD2018(std::string_view file_name)
{
  std::ifstream input_file(file_name.data());
  std::string line = std::string();
  std::string delim = "()"; // including blank (" ")

  std::size_t pos_dot   = file_name.find("input", 0);
  std::size_t pos_slash = file_name.find_last_of("/\\");

  design_name_ = file_name.substr(pos_slash + 1, pos_dot - pos_slash - 2);

  int num_track_merge = 0;
  int num_track_skip = 0;

  auto readLayer = [&] ()
  {
    std::string line_layer;
    while(std::getline(input_file, line_layer))
    {
      if(line_layer == "ENDLAYERS")
        break;

      auto tokens = tokenize(line_layer, delim);

      int layer_index = static_cast<int>(layers_.size());
      std::string name = tokens[0];
      bool isVertical = (tokens[1] == "vertical") ? true : false;
      int spacing = std::stoi(tokens[2]);

      Layer* new_layer = new Layer(layer_index, name, isVertical, spacing);
      layers_.push_back(new_layer);
    }

    for(auto layer_ptr : layers_)
    {
      id2layer_[layer_ptr->getIndex()] = layer_ptr;
      name2Layer_[layer_ptr->getName()] = layer_ptr;
    }
  };

  auto readTrack = [&] ()
  {
    std::map<int, std::vector<Track*>> offset2tracks;

    std::string line_track;
    while(std::getline(input_file, line_track))
    {
      if(line_track == "ENDTRACKS")
        break;

      auto tokens = tokenize(line_track, delim);

      const Layer* layer = name2Layer_[tokens[0]];
      int lx = std::stoi(tokens[1]);
      int ly = std::stoi(tokens[2]);
      int ux = std::stoi(tokens[3]);
      int uy = std::stoi(tokens[4]);
      int width = std::stoi(tokens[5]);

      int offset = layer->isVertical() ? lx : ly;

      bool if_skip = false;
      bool if_merge = false;
      Track* track_to_merge = nullptr;
      auto& tracks_from_table = offset2tracks[offset];
      for(auto& track_same_offset : tracks_from_table)
      {
        if(track_same_offset->getLayer() == layer)
        {
          int old_width = track_same_offset->getWidth();
          int old_lx = track_same_offset->getLx();
          int old_ly = track_same_offset->getLy();
          int old_ux = track_same_offset->getUx();
          int old_uy = track_same_offset->getUy();

          if(old_width == width && 
             old_lx == lx && old_ly == ly && old_ux == ux && old_uy == uy)
          {
            if_skip = true;
            break;
          }

          //if(track_same_offset->getWidth() != width)
          {
            if(layer->isVertical())
            {
              if(uy == old_ly || ly == old_uy)
              {
                if_merge = true;
                track_to_merge = track_same_offset;
                break;
              }
            }
            else
            {
              if(ux == old_lx || lx == old_ux)
              {
                if_merge = true;
                track_to_merge = track_same_offset;
                break;
              }
            }
          }
        }
      }

      if(if_skip == true)
      {
        num_track_skip++;
        continue;
      }

      if(if_merge == false)
      {
        Track* new_track = new Track(lx, ly, ux, uy, width, layer);

        // To detect non-regular track
        offset2tracks[offset].push_back(new_track);
        tracks_.push_back(new_track);
        layer2TrackVector_[layer].push_back(new_track);
      }
      else
      {
        num_track_merge++;
        int old_lx = track_to_merge->getLx();
        int old_ly = track_to_merge->getLy();
        int old_ux = track_to_merge->getUx();
        int old_uy = track_to_merge->getUy();

        if(lx < old_lx) track_to_merge->setLx(lx);
        if(ly < old_ly) track_to_merge->setLy(ly);
        if(ux > old_ux) track_to_merge->setUx(ux);
        if(uy > old_uy) track_to_merge->setUy(uy);
      }
    }
  };


  auto createNet = [&] (const std::string& name, Bus* bus)
  {
    std::string line_net;

    int bit = bus->getNets().size();
    Net* new_net = new Net(bit, name, bus);
    bus->addNet(new_net);
    nets_.push_back(new_net);
    name2Net_[name] = new_net;

    int num_pin_this_net = 0;
    while(std::getline(input_file, line_net))
    {
      if(line_net == "ENDBIT")
        break;

      auto tokens = tokenize(line_net, delim);

      const Layer* layer = name2Layer_[tokens[0]];
      int lx = std::stoi(tokens[1]);
      int ly = std::stoi(tokens[2]);
      int ux = std::stoi(tokens[3]);
      int uy = std::stoi(tokens[4]);

      Pin* new_pin = new Pin(lx, ly, ux, uy, layer, new_net);
      pins_.push_back(new_pin);
      new_net->addPin(new_pin);
      new_pin->setName("pin" + std::to_string(num_pin_this_net) + "_" + name);
      num_pin_this_net++;
    }

    Pin* pin1 = new_net->getPins()[0];
    Pin* pin2 = new_net->getPins()[1];

    const Layer* pin1_layer = pin1->getLayer();
    const Layer* pin2_layer = pin2->getLayer();

    if(pin1_layer->isVertical() == pin2_layer->isVertical())
    { 
      if(pin1_layer->isVertical())
      {
        if(pin1->getCy() < pin2->getCy())
        {
          new_net->setSrcPin(pin1);
          new_net->setDstPin(pin2);
        }
        else
        {
          new_net->setSrcPin(pin2);
          new_net->setDstPin(pin1);
        }
      }
      else
      {
        if(pin1->getCx() < pin2->getCx())
        {
          new_net->setSrcPin(pin1);
          new_net->setDstPin(pin2);
        }
        else
        {
          new_net->setSrcPin(pin2);
          new_net->setDstPin(pin1);
        }
      }
    }
    else
    {
      if(pin1_layer->getIndex() < pin2_layer->getIndex())
      {
        new_net->setSrcPin(pin1);
        new_net->setDstPin(pin2);
      }
      else
      {
        new_net->setSrcPin(pin2);
        new_net->setDstPin(pin1);
      }
    }
  };

  auto readOneBus = [&] (const std::string& bus_name)
  {
    std::string line_bus;
    std::vector<std::string> tokens;

    // <NUM_BIT>
    std::getline(input_file, line_bus);
    tokens = tokenize(line_bus, delim);
    assert(tokens.size() == 1);
    int num_bit = std::stoi(tokens[0]);

    // <NUM_PIN>
    std::getline(input_file, line_bus);
    tokens = tokenize(line_bus, delim);
    assert(tokens.size() == 1);
    int num_pin = std::stoi(tokens[0]);

    Bus* new_bus = new Bus(num_pin, bus_name);
    buses_.push_back(new_bus);

    // WIDTH <NUM_WIDTH>
    std::getline(input_file, line_bus);
    tokens = tokenize(line_bus, delim);
    assert(tokens[0] == "WIDTH");
    int num_width = std::stoi(tokens[1]);
    assert(num_width = static_cast<int>(layers_.size()));

    // Read width constraint for each layer
    while(std::getline(input_file, line_bus))
    {
      if(line_bus == "ENDWIDTH")
        break;

      tokens = tokenize(line_bus, delim);
      assert(tokens.size() == 1);

      int width = std::stoi(tokens[0]);
      new_bus->addWidth(width);
    }

    // Read Pin Shape == Create Net
    while(std::getline(input_file, line_bus))
    {
      if(line_bus == "ENDBUS")
        break;

      auto tokens = tokenize(line_bus, delim);
      if(tokens[0] == "BIT")
      {
        const std::string net_name = tokens[1];
        createNet(net_name, new_bus);
      }
    }

    auto& nets = new_bus->getNets();
    std::sort(nets.begin(), nets.end(), 
              [&] (Net* n1, Net* n2) { return n1->getBit() < n2->getBit(); } );
  };

  auto readBus = [&] ()
  {
    std::string line_bus;
    std::vector<std::string> tokens;

    // BUS <BUS_NAME>
    while(std::getline(input_file, line_bus))
    {
      if(line_bus == "ENDBUSES")
        break;

      tokens = tokenize(line_bus, delim);
      assert(tokens[0] == "BUS");
      const std::string bus_name = tokens[1];

      readOneBus(bus_name);
    }
  };

  auto readObstacle = [&] ()
  {
    std::string line_obs;
    std::vector<std::string> tokens;

    while(std::getline(input_file, line_obs))
    {
      if(line_obs == "ENDOBSTACLES")
        break;

      tokens = tokenize(line_obs, delim);
      const Layer* layer = name2Layer_[tokens[0]];
      int lx = std::stoi(tokens[1]);
      int ly = std::stoi(tokens[2]);
      int ux = std::stoi(tokens[3]);
      int uy = std::stoi(tokens[4]);

      Obstacle* new_obs = new Obstacle(lx, ly, ux, uy, layer);
      obstacles_.push_back(new_obs);
    }
  };

  while(std::getline(input_file, line))
  {
    const auto tokens = tokenize(line, "()");

    if(tokens[0] == "RUNTIME") runtime_limit_ = std::stoi(tokens[1]) * 60; // in sec
    if(tokens[0] == "ALPHA")   alpha_   = std::stoi(tokens[1]);
    if(tokens[0] == "BETA")    beta_    = std::stoi(tokens[1]);
    if(tokens[0] == "GAMMA")   gamma_   = std::stoi(tokens[1]);
    if(tokens[0] == "DELTA")   delta_   = std::stoi(tokens[1]);
    if(tokens[0] == "EPSILON") epsilon_ = std::stoi(tokens[1]);

    if(tokens[0] == "DESIGN_BOUNDARY")
    {
      dieLx_ = std::stoi(tokens[1]);
      dieLy_ = std::stoi(tokens[2]);
      dieUx_ = std::stoi(tokens[3]);
      dieUy_ = std::stoi(tokens[4]);
    }

    if(tokens[0] == "LAYERS")
    {
      int num_layer = std::stoi(tokens[1]);
      readLayer();
      assert(static_cast<int>(layers_.size()) == num_layer);
    }

    if(tokens[0] == "TRACKS")
    {
      int num_track = std::stoi(tokens[1]);
      readTrack();
      // assert(static_cast<int>(tracks_.size()) == num_track);
      assert(static_cast<int>(tracks_.size()) == num_track - num_track_merge - num_track_skip);
    }

    if(tokens[0] == "BUSES")
    {
      int num_bus = std::stoi(tokens[1]);
      readBus();
      assert(static_cast<int>(buses_.size()) == num_bus);
    }

    if(tokens[0] == "OBSTACLES")
    {
      int num_obs = std::stoi(tokens[1]);
      readObstacle();
      assert(static_cast<int>(obstacles_.size()) == num_obs);
    }
  }
  input_file.close();
}

void 
Router::writeLef(std::string_view file_name) const
{
  std::ofstream output(file_name.data());

  if(!output.good()) 
    std::cerr << "Cannot open " << file_name << std::endl;

  // INITIAL LEF description
  output << "VERSION 5.8 ;" << std::endl;
  output << "DIVIDERCHAR \"/\" ;" << std::endl;
  output << "BUSBITCHARS \"[]\" ;" << std::endl;
  output << "UNITS" << std::endl;
  output << "  DATABASE MICRONS 1000 ;" << std::endl;
  output << "END UNITS" << std::endl;
  output << "MANUFACTURINGGRID 0.001 ;" << std::endl;
  output << std::endl;
  
  for(const auto layer : layers_)
  {
    auto layer_name = layer->getName();
    int spacing = layer->getSpacing();
    int width = buses_[0]->getLayerWidth(layer->getIndex());

    output << "LAYER " << layer_name << std::endl;
    output << "  TYPE ROUTING ;" << std::endl;
    output << "  DIRECTION ";
    if(layer->isVertical())
      output << "VERTICAL ;" << std::endl;
    else
      output << "HORIZONTAL ;" << std::endl;
    
    output << "  PITCH " << static_cast<float>(width) /  500 << " ;" << std::endl;
    output << "  WIDTH " << static_cast<float>(width) / 1000 << " ;" << std::endl;
    output << "  SPACING " << (static_cast<float>(spacing)) / 1000 << " ;" << std::endl;
    output << "END " << layer_name << std::endl;
    output << std::endl;
  }

  std::cout << "Write " << file_name << std::endl;
}

void 
Router::writeDef(std::string_view file_name, bool debug) const
{
  std::ofstream def_output(file_name.data());

  if(!def_output.good()) 
    std::cerr << "Cannot open " << file_name << std::endl;

  // INITIAL DEF description
  def_output << "VERSION 5.8 ;" << std::endl;
  def_output << "DIVIDERCHAR \"/\" ;" << std::endl;
  def_output << "BUSBITCHARS \"[]\" ;" << std::endl;
  def_output << "DESIGN " << design_name_ << " ;" << std::endl;
  def_output << "UNITS DISTANCE MICRONS 1000 ;" << std::endl;
  def_output << std::endl;

  // DIEAREA
  def_output << "DIEAREA ";
  def_output << "( " << dieLx_ << " " << dieLy_ << " ) ";
  def_output << "( " << dieUx_ << " " << dieUy_ << " ) ;" << std::endl;
  def_output << std::endl;
   
  // TRACKS
  for(const auto& [layer, track_vector] : layer2TrackVector_)
  {
    for(auto track : track_vector)
    {
      def_output << "TRACKS ";
      if(layer->isVertical())
        def_output << "X " << track->getLx() << " DO 1 STEP 0 ";
      else
        def_output << "Y " << track->getLy() << " DO 1 STEP 0 ";
      def_output << "LAYER " << layer->getName() << " ; " << std::endl;
    }
  }

  // COMPONENTS
  def_output << "COMPONENTS 0 ;" << std::endl;
  def_output << "END COMPONENTS" << std::endl;
  def_output << std::endl;
  
  // PINS 
  def_output << "PINS " << pins_.size() << " ;" << std::endl;
  for(const auto pin : pins_)
  {
    int pinLx = pin->getLx();
    int pinLy = pin->getLy();
    int pinUx = pin->getUx();
    int pinUy = pin->getUy();
    int pinCx = pin->getCx();
    int pinCy = pin->getCy();
    const Net* net = pin->getNet();

    def_output << "- " << pin->getName() << " + NET " << net->getName() << std::endl;
    def_output << "  + LAYER " << pin->getLayer()->getName();
    def_output << " ( " << pinLx - pinCx << " " << pinLy - pinCy << " )";
    def_output << " ( " << pinUx - pinCx << " " << pinUy - pinCy << " )" << std::endl;
    def_output << "  + PLACED ( " << pinCx << " " << pinCy << " ) N ;" << std::endl;
  }

  def_output << "END PINS" << std::endl;
  def_output << std::endl;

  // NETS
  def_output << "NETS " << nets_.size() << " ;" << std::endl;
  for(const auto net : nets_)
  {
    if(net->getBus()->isMultiBend() == false && debug == true)
      continue; 

    std::set<std::string> drv_list;
//    drv_list.insert("bus1");
//    drv_list.insert("bus2");
//    drv_list.insert("bus8");
//    drv_list.insert("bus11");
//    drv_list.insert("bus14");
//    drv_list.insert("bus18");
//    drv_list.insert("bus28");
//    drv_list.insert("bus31");
//    drv_list.insert("bus32");
//    drv_list.insert("bus33");
//    drv_list.insert("bus35");
//    drv_list.insert("bus29");
//    drv_list.insert("bus30");
//    drv_list.insert("bus34");
//    drv_list.insert("bus35");
//    drv_list.insert("bus45");
//    drv_list.insert("bus47");
    //std::string bus_name = std::string(net->getBus()->getName());
    //if(drv_list.count(bus_name) == 0)
    //  continue;

    def_output << "- " << net->getName() << std::endl;
    def_output << " ";

    const auto& pin_vector = net->getPins();
    for(const auto pin : pin_vector)
      def_output << " ( PIN " << pin->getName() << " )";

    def_output << std::endl;
    const auto paths = net->getWirePaths();
    for(const auto& seg : paths)
    {
      def_output << "  ";
      if(seg == paths.front())
        def_output << "+ ROUTED ";
      else
        def_output << "NEW ";

      int layer_idx = seg->layer;
      const auto layer = id2layer_.at(layer_idx);
      
      const auto& width_list = net->getBus()->getWidthList();
      int width = width_list[layer_idx];

      int x1 = seg->x1;
      int y1 = seg->y1;
      int x2 = seg->x2;
      int y2 = seg->y2;

      def_output << layer->getName() << " ";
      def_output << "( " << (x1 + x2) / 2 << " " << (y1 + y2) / 2 << " ) ";

      if(layer->isVertical())
      {
        int length = std::abs(y2 - y1);
        def_output << "RECT ( " << 0 - width / 2 << " " << 0 - length / 2 << " ";
        def_output << 0 + width / 2 << " " << 0 + length / 2 << " )" << std::endl;
      }
      else 
      {
        int length = std::abs(x2 - x1);
        def_output << "RECT ( " << 0 - length / 2 << " " << 0 - width / 2 << " ";
        def_output << 0 + length / 2 << " " << 0 + width / 2 << " )" << std::endl;
      }
    }
    def_output << " ;" << std::endl;
  }

  def_output << "END NETS" << std::endl;
  def_output << std::endl;

  def_output << "BLOCKAGES " << obstacles_.size() << " ;" << std::endl;
  for(const auto obs : obstacles_)
  {
    int obsLx = obs->getLx();
    int obsLy = obs->getLy();
    int obsUx = obs->getUx();
    int obsUy = obs->getUy();

    def_output << "  - LAYER " << obs->getLayer()->getName() << std::endl;
    def_output << "     RECT ";
    def_output << "( " << obsLx << " " << obsLy << " ) "; 
    def_output << "( " << obsUx << " " << obsUy << " ) ;" << std::endl;
  }

  // To draw non-regular tracks
//  for(const auto track : tracks_)
//  {
//    //if(track->getLayer()->getIndex() != 2)
//    //  continue;
//
//    int trackLx = track->getLx();
//    int trackLy = track->getLy();
//    int trackUx = track->getUx();
//    int trackUy = track->getUy();
//
//    if(track->isVertical())
//    {
//      trackLx -= 1;
//      trackUx += 1;
//    }
//    else
//    {
//      trackLy -= 1;
//      trackUy += 1;
//    }
//
//    def_output << "  - LAYER " << track->getLayer()->getName() << std::endl;
//    def_output << "     RECT ";
//    def_output << "( " << trackLx << " " << trackLy << " ) "; 
//    def_output << "( " << trackUx << " " << trackUy << " ) ;" << std::endl;
//  }

  def_output << "END BLOCKAGES" << std::endl;
  def_output << std::endl;

  def_output << "END DESIGN" << std::endl;

  std::cout << "Write " << file_name << std::endl;
}

void 
Router::writeOutput(std::string_view file_name) const
{ 
  std::ofstream output(file_name.data());

  if(!output.good()) 
    std::cerr << "Cannot open " << file_name << std::endl;

  for(const auto bus : buses_)
  {
    output << "BUS " << bus->getName() << std::endl;

    for(const auto net : bus->getNets())
    {
      const auto& paths = net->getWirePaths();

      output << "BIT " << net->getName() << std::endl;
      output << "PATH " << paths.size() << std::endl;

      const int num_path = static_cast<int>(paths.size());

      for(int i = 0; i < num_path; i++)
      {
        const auto path = paths[i];
        int layer = path->layer;
        int seg_x1 = path->x1;
        int seg_y1 = path->y1;
        int seg_x2 = path->x2;
        int seg_y2 = path->y2;

        auto layer_name = id2layer_.at(layer)->getName();
         
        output << layer_name << " ";
        output << "(" << seg_x1 << " " << seg_y1 << ") ";

        if(seg_x1 != seg_x2 || seg_y1 != seg_y2)
          output << "(" << seg_x2 << " " << seg_y2 << ") ";
        output << std::endl;
      }

      output << "ENDPATH" << std::endl;
      output << "ENDBIT" << std::endl;
    }
    output << "ENDBUS" << std::endl;
  }
}


void
Router::printInfo() const
{
  std::cout << "--------------------------------------------" << std::endl;
  std::cout << "Runtime  : " << runtime_limit_ << std::endl;
  std::cout << "Alpha    : " << alpha_   << std::endl;
  std::cout << "Beta     : " << beta_    << std::endl;
  std::cout << "Gamma    : " << delta_   << std::endl;
  std::cout << "Epsilon  : " << epsilon_ << std::endl;
  std::cout << "NumLayer : " << layers_.size() << std::endl;
  std::cout << "NumTrack : " << tracks_.size() << std::endl;
  std::cout << "NumNet   : " << nets_.size() << std::endl;
  std::cout << "NumBus   : " << buses_.size() << std::endl;
  std::cout << "NumObs   : " << obstacles_.size() << std::endl;

  printf("\n");
  printf("Die Information\n");
  printf("(%d, %d) - (%d, %d)\n", 
          dieLx_, dieLy_, dieUx_, dieUy_);

  printf("\n");
  printf("Bus Information\n");
  for(const auto bus : buses_)
  {
    std::string_view bus_name = bus->getName();
    printf("%-5s ", bus_name.data());
    printf("| # Net : %3d ", static_cast<int>(bus->getNets().size()));

    const Net* ref_net = bus->getNets().back();
    const Layer* layer_1 = ref_net->getPins()[0]->getLayer();
    const Layer* layer_2 = ref_net->getPins()[1]->getLayer();

    auto layer_1_name = layer_1->getName();
    auto layer_2_name = layer_2->getName();
    printf("(%-3s - %-3s) ", layer_1_name.data(), layer_2_name.data());

    const auto src_mpin = bus->getSrcMultiPin();
    const auto dst_mpin = bus->getDstMultiPin();

    if(src_mpin->isForward() && dst_mpin->isForward())
      printf("F - F\n");
    else if(src_mpin->isForward() && dst_mpin->isReverse())
      printf("F - R\n");
    else if(src_mpin->isReverse() && dst_mpin->isForward())
      printf("R - F\n");
    else
      printf("R - R\n");
  }

  printf("\n");
  printf("Track Information\n");
	for(int layer_idx = 0; layer_idx <= getTopLayer(); layer_idx++)
	{
		auto layer = id2layer_.at(layer_idx);
		auto& track_vector = layer2TrackVector_.at(layer);
    std::string direction_str = layer->isVertical() ? "V" : "H";
    printf("%s Layer : %-3s | # Tracks : %5d\n", direction_str.c_str(),
            layer->getName().data(), static_cast<int>(track_vector.size()));
	}

  std::cout << "--------------------------------------------" << std::endl;
}

}
