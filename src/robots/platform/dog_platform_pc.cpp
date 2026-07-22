#include "../dog_platform.h"
#include <zygo/app/sim_clock.h>

using namespace zygo;

extern SimClock g_sim;


double dogTimeSeconds()
{
  //return g_sim.timeSinceAppStart_withoutPauses();
  return g_sim.simTime();
}

void dogDelayMs( unsigned ms )
{
  (void)ms; // no hard delays in the sim - the physics must keep stepping
}
