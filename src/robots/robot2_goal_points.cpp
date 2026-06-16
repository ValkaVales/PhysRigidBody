#include "robot2_dog_leg.h"


bool Robot2Dog_Leg::moveFootTo( Vector3 const& target_pos ) // returns false, if can NOT move
{
  JointAngles preferred_q;
  preferred_q.q0 = motor0->curPosRad();
  preferred_q.q1 = motor1->curPosRad();
  preferred_q.q2 = motor2->curPosRad();

  JointAngles q;
  if ( !leg_kinematics.inverse( target_pos, preferred_q, q ) )
  {
    printf( "inverse kinematics failed.  target_pos (%0.4f, %0.4f, %0.4f)\r\n", target_pos.x, target_pos.y, target_pos.z );
    return false;
  }

  motor0->setDestPosRad( q.q0 );
  motor1->setDestPosRad( q.q1 );
  motor2->setDestPosRad( q.q2 );
  return true;
}

void Robot2Dog_Leg::moveToNextGoalPoint( int next_goal_point_idx )
{
  int goal_points_count = (int)goal_points.size();

  while ( true )
  {
    prev_goal_point_idx = next_goal_point_idx;
    next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

    Vector3 const& p2 = goal_points[next_goal_point_idx].p;
    if ( moveFootTo( p2 ) )
      break;
  }
}

void Robot2Dog_Leg::initGoalPoints()
{
  double switch_to_dist = 0.1;

  goal_points.push_back( GoalPoint(  -250, 0,   60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(  -150, 0,  110, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(  -250, 0,  -60, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(  -150, 0, -120, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(   120, 0, -300, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   120, 0, -200, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(   180, 0, -290, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(     0, 0, -195, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(     0, 0, -350, 10, switch_to_dist ) );

  goal_points.push_back( GoalPoint(     0, -150, -195, 10, switch_to_dist ) );
  goal_points.push_back( GoalPoint(     0,  100, -350, 10, switch_to_dist ) );

  Vector3 const& p2 = goal_points[0].p;
  moveFootTo( p2 );
}

void Robot2Dog_Leg::processGoalPoints()
{
  int goal_points_count = (int)goal_points.size();
  int next_goal_point_idx = (prev_goal_point_idx + 1) % goal_points_count;

  GoalPoint const& next_gp = goal_points[next_goal_point_idx];

  Vector3 const& p0 = (prev_goal_point_idx < 0) ? start_point : goal_points[prev_goal_point_idx].p;
  Vector3 const& p1 = next_gp.p;

  JointAngles ja;
  ja.q0 = motor0->curPosRad();
  ja.q1 = motor1->curPosRad();
  ja.q2 = motor2->curPosRad();

  Vector3 cur_p = leg_kinematics.forward( ja );

  double dist_to_goal = cur_p.distTo( p1 );

  if ( dist_to_goal <= next_gp.switch_dist )
    moveToNextGoalPoint( next_goal_point_idx );
}

