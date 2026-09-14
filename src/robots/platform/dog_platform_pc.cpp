#include "../dog_platform.h"
//#include <zygo/app/sim_clock.h>
#include <chrono>

using namespace zygo;

//extern SimClock g_sim;


// Monotonic wall-clock time since the first call.
//
// This used to read a GLOBAL SimClock (extern SimClock g_sim), which made every program that links the robot obliged to define one,
// and - worse - tied the gait phase of every robot in the process to a single shared clock.
// 
// RobotDog now keeps its own time base (the sum of the dt it is stepped with), so nothing in the shared robot code calls this any more;
// it stays because the platform contract declares it, and because a wall clock is what the stm32 side actually returns.
double dogTimeSeconds()
{
  //return g_sim.timeSinceAppStart_withoutPauses();
  //return g_sim.simTime();

  static const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();

  return std::chrono::duration<double>( std::chrono::steady_clock::now() - start ).count();
}

void dogDelayMs( unsigned ms )
{
  (void)ms; // no hard delays in the sim - the physics must keep stepping
}
