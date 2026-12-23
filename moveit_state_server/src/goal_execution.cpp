#include "moveit_state_server/goal_execution.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <utility>

namespace moveit_state_server
{

namespace
{
bool contains( const std::vector<std::string> &names, const std::string &name )
{
  return std::find( names.begin(), names.end(), name ) != names.end();
}
} // namespace

std::vector<std::string> controllersForMotion( const std::vector<std::string> &group_joints,
                                               const std::vector<std::string> &target_joints,
                                               const std::vector<std::string> &gripper_joints )
{
  std::vector<std::string> controllers = { "arm_trajectory_controller" };
  const bool moves_gripper =
      std::any_of( gripper_joints.begin(), gripper_joints.end(), [&]( const std::string &joint ) {
        return contains( group_joints, joint ) && contains( target_joints, joint );
      } );
  if ( moves_gripper )
    controllers.push_back( "gripper_trajectory_controller" );
  return controllers;
}

std::string switchAndMove( const controller_orchestrator::ControllerOrchestrator &orchestrator,
                           const std::vector<std::string> &controllers,
                           const std::function<std::string()> &move,
                           const std::function<bool()> &is_canceled, int timeout_s )
{
  // The async call reports the controller manager's reason, which the blocking one only logs
  auto answer = std::make_shared<std::promise<std::pair<bool, std::string>>>();
  auto answered = answer->get_future();
  orchestrator.smartSwitchControllerAsync(
      controllers,
      [answer]( bool success, const std::string &message ) {
        answer->set_value( { success, message } );
      },
      timeout_s );
  // The orchestrator answers within its timeout plus one second, unless it is destroyed first
  const auto bound = std::chrono::seconds( timeout_s + 2 );
  if ( answered.wait_for( bound ) != std::future_status::ready )
    return "Controller switch failed: no answer within " + std::to_string( bound.count() ) + " s";
  const auto [switched, reason] = answered.get();
  if ( !switched )
    return "Controller switch failed: " + reason;
  return is_canceled() ? "Canceled" : move();
}

std::string moveWithMoveIt( rclcpp_action::Client<moveit_msgs::action::MoveGroup> &client,
                            const moveit_msgs::action::MoveGroup::Goal &goal,
                            const std::function<void()> &stop_arm,
                            const std::function<bool()> &is_canceled,
                            std::chrono::milliseconds timeout )
{
  using GoalHandle = rclcpp_action::ClientGoalHandle<moveit_msgs::action::MoveGroup>;
  if ( !client.wait_for_action_server( std::chrono::seconds( 5 ) ) )
    return "MoveIt is not available";
  if ( is_canceled() )
    return "Canceled";

  const auto is_ready = []( const auto &future, std::chrono::milliseconds wait ) {
    return future.wait_for( wait ) == std::future_status::ready;
  };
  constexpr std::chrono::milliseconds kPollInterval{ 10 };

  // A goal we gave up on may still be accepted and would then move the arm
  const auto given_up = std::make_shared<std::atomic<bool>>( false );
  rclcpp_action::Client<moveit_msgs::action::MoveGroup>::SendGoalOptions options;
  options.goal_response_callback = [&client, given_up]( const GoalHandle::SharedPtr &goal_handle ) {
    if ( goal_handle && *given_up )
      client.async_cancel_goal( goal_handle );
  };
  const auto goal_future = client.async_send_goal( goal, options );
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while ( !is_ready( goal_future, kPollInterval ) ) {
    if ( std::chrono::steady_clock::now() < deadline )
      continue;
    *given_up = true;
    // The answer may have arrived just before
    if ( !is_ready( goal_future, std::chrono::milliseconds( 0 ) ) )
      return "MoveIt did not answer";
  }
  const auto goal_handle = goal_future.get();
  if ( !goal_handle )
    return "MoveIt rejected the goal";

  const auto result_future = client.async_get_result( goal_handle );
  while ( !is_ready( result_future, kPollInterval ) ) {
    if ( !is_canceled() )
      continue;
    try {
      client.async_cancel_goal( goal_handle );
    } catch ( const rclcpp_action::exceptions::UnknownGoalHandleError & ) {
      // It ended in the meantime
    }
    stop_arm();
    // MoveIt only ends the goal after planning, and crashes on a new goal before that
    const auto planning_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>( goal.request.allowed_planning_time ) );
    return is_ready( result_future, timeout + planning_time )
               ? "Canceled"
               : "MoveIt did not end the canceled motion";
  }
  return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED ? "" : "Motion failed";
}

moveit_state_server_msgs::action::GoToStoredState::Result goalResult( const std::string &failure )
{
  moveit_state_server_msgs::action::GoToStoredState::Result result;
  result.success = failure.empty();
  result.message = failure;
  return result;
}

} // namespace moveit_state_server
