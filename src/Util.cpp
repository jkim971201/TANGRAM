#include "Util.h"

ChronoPoint captureTime()
{
  return std::chrono::high_resolution_clock::now();
}

double evalTime(const ChronoPoint& start)
{
  auto time_here = std::chrono::high_resolution_clock::now();
  std::chrono::duration<double> duration_double = time_here - start;
  return duration_double.count();
}

void runMultiThread(
  int num_jobs,
  int num_thread_input,
  const std::function<void(int)>& closure)
{
  // We don't have to assign too many threads if there are only few jobs.
  int num_thread = std::min(num_jobs, num_thread_input);
          
  if(num_thread <= 1)
  {
    for(int i = 0; i < num_jobs; ++i)
      closure(i);
  }
  else
  {
    int global_job_idx = 0;
    std::mutex mtx;
    auto thread_func = [&](int threadIdx)
    {
      int job_idx;
      while(true)
      {
        // We can avoid racing problem by using "mutex"
        mtx.lock();
        job_idx = global_job_idx++;
        mtx.unlock();
        if(job_idx >= num_jobs)
          break;
        closure(job_idx);
      }
    };
        
    std::thread threads[num_thread];
    for(int i = 0; i < num_thread; i++)
      threads[i] = std::thread(thread_func, i);
      
    // Real Execution
    for(int i = 0; i < num_thread; i++)
      threads[i].join();
  }
}
