#include "robot_dog_leg.h"


bool RobotDog_Leg::moveFootTo( Vector3 const& target_local_pos_m ) // returns false, if can NOT move
{
  phys::JointAngles preferred_q;
  preferred_q.q0 = motor0->curPosRad();
  preferred_q.q1 = motor1->curPosRad();
  preferred_q.q2 = motor2->curPosRad();

  phys::JointAngles q;
  if ( !leg_kinematics.inverse( target_local_pos_m, preferred_q, q ) )
  {
    printf( "inverse kinematics failed.  target_pos (%0.4f, %0.4f, %0.4f)\r\n", target_local_pos_m.x, target_local_pos_m.y, target_local_pos_m.z );
    return false;
  }

  motor0->setDestPosRad( q.q0 );
  motor1->setDestPosRad( q.q1 );
  motor2->setDestPosRad( q.q2 );
  return true;
}

void RobotDog_Leg::moveToNextGoalPoint( int next_goal_point_idx )
{
  int goal_points_count = (int)goal_points.size();
  if ( goal_points_count == 0 )
    return;

  for ( int attempt = 0; attempt < goal_points_count; ++attempt )
  {
    prev_goal_point_idx = next_goal_point_idx;
    next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

    //GoalPoint const& gp1 = goal_points[prev_goal_point_idx];
    GoalPoint const& gp2 = goal_points[next_goal_point_idx];

    //Vector3 const& p1 = gp1.p;
    Vector3 const& p2 = gp2.pos_local_m;

    //Real progress = elapsed / gp2.duration;
    //Vector3 target = Vector3::lerpVector( p1, p2, progress );

    if ( moveFootTo( p2 ) )
      return;
  }

  printf( "RobotDog_Leg::moveToNextGoalPoint( next_goal_point_idx %d )  no reachable goal points\r\n", next_goal_point_idx );
  throw;
}

void RobotDog_Leg::initGoalPoints()
{
  Real switch_to_dist = 5.0f;

  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint( 230, 0,   70, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,   60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint( 150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   120, 0, -300, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   180, 0, -290, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, 0, -350, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -360, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0, 0, -370, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   0, -50, -280, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   0,  50, -350, 10, switch_to_dist ) );

  Vector3 const& p2 = goal_points[0].pos_local_m;
  moveFootTo( p2 );
}

void RobotDog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  if ( goal_points_count == 0 )
    return;

  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];

  //Vector3 const& p0 = (prev_goal_point_idx < 0) ? start_point : goal_points[prev_goal_point_idx].pos_local_m;
  Vector3 const& p1 = next_gp.pos_local_m;

  phys::JointAngles ja;
  ja.q0 = motor0->curPosRad();
  ja.q1 = motor1->curPosRad();
  ja.q2 = motor2->curPosRad();

  Vector3 current_local_m = leg_kinematics.forward( ja );

  Real dist_to_goal = current_local_m.distTo( p1 );

  if ( !was_moved_to_first_goal_point || dist_to_goal <= next_gp.switch_dist_m )
  {
    was_moved_to_first_goal_point = true;
    //HAL_Delay( 800 );
    moveToNextGoalPoint( next_goal_point_idx );
  }
}

