#ifndef UTIL_H
#define UTIL_H

#define ANSI_RED        "\e[0;31m"
#define ANSI_GREEN      "\e[0;32m"
#define ANSI_YELLOW     "\e[0;33m"
#define ANSI_BLUE       "\e[0;34m"
#define ANSI_CYAN       "\e[0;36m"
#define ANSI_RESET      "\e[0;0m"

#define ANSI_RED_BOLD   "\e[1;31m"
#define ANSI_CYAN_BOLD  "\e[1;36m"
#define ANSI_WHITE_BOLD "\e[1;37m"

#include <chrono>
#include <thread>
#include <functional>

using ChronoPoint = std::chrono::system_clock::time_point;

ChronoPoint captureTime();

double evalTime(const ChronoPoint& start);

void runMultiThread(
  int num_jobs,
  int num_thread_input,
  const std::function<void(int)>& closure);

#endif
