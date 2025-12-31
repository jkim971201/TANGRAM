#include <string>
#include <cassert>
#include <chrono>
#include <iostream>
#include <filesystem>

#include "Router.h"

inline const std::string getName(const std::string& input)
{
  int dot_pos = static_cast<int>(input.find_last_of('.'));
  int slash_pos = static_cast<int>(input.find_last_of('/'));

  if(slash_pos == std::string::npos)
    slash_pos = -1;
  if(slash_pos > dot_pos)
    assert(0);

  return input.substr(slash_pos + 1, dot_pos - slash_pos - 1);
}

int main(int argc, char** argv)
{
  if(argc != 3) 
  {
    std::cerr << "Usage : ./bus_router <input file name> <output file name>" << std::endl;
    exit(1);
  }

  const std::string input_file_name  = argv[1];
  const std::string output_file_name = argv[2];
  const std::string bench_name   = getName(input_file_name);
  const std::string out_dir_name = std::filesystem::absolute(output_file_name).parent_path();
  
  const std::string lef_name = out_dir_name + "/" + bench_name + ".lef";
  const std::string def_name = out_dir_name + "/" + bench_name + ".def";

  std::cout << "Input  : " << std::filesystem::absolute(input_file_name) << std::endl;
  std::cout << "Output : " << std::filesystem::absolute(output_file_name) << std::endl;
  std::cout << "Bench  : " << bench_name << std::endl;

  auto t1 = std::chrono::high_resolution_clock::now();

  auto router = busroute::Router::getRouter();
  router->run(input_file_name);

  auto t2 = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double> runtime = t2 - t1;

  router->writeOutput(output_file_name);
  router->writeLef(lef_name);
  router->writeDef(def_name);
  router->writeDef(out_dir_name + "/" + bench_name + "_debug.def", true);

  std::cout << "End - Total Time : " << runtime.count() << std::endl;
  return 0;
}
