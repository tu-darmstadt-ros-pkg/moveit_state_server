#ifndef MOVEIT_STATE_SERVER__GOAL_EXECUTION_HPP_
#define MOVEIT_STATE_SERVER__GOAL_EXECUTION_HPP_

#include <chrono>
#include <functional>
#include <string>
#include <vector>

#include <controller_orchestrator/controller_orchestrator.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_state_server_msgs/action/go_to_stored_state.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace moveit_state_server
{

/**
 * The controllers a motion needs: the arm's, plus the gripper's only when one of @p gripper_joints
 * moves, that is one in both @p group_joints and @p target_joints. Otherwise the gripper's
 * controller is left alone, so a grasp it holds is kept.
 */
std::vector<std::string> controllersForMotion( const std::vector<std::string> &group_joints,
                                               const std::vector<std::string> &target_joints,
                                               const std::vector<std::string> &gripper_joints );

/**
 * Switches to @p controllers within @p timeout_s, then runs @p move unless the switch failed or
 * @p is_canceled returns true. Waits at most two seconds longer for the switch's answer.
 * @return Empty on success, otherwise why the goal failed.
 */
std::string switchAndMove( const controller_orchestrator::ControllerOrchestrator &orchestrator,
                           const std::vector<std::string> &controllers,
                           const std::function<std::string()> &move,
                           const std::function<bool()> &is_canceled, int timeout_s = 5 );

/**
 * Plans and executes @p goal with MoveIt until it ends or @p is_canceled returns true. A canceled
 * goal is canceled in MoveIt too. @p stop_arm is called on a cancel and has to work without MoveIt.
 * @p timeout bounds the wait for MoveIt's answer, and after the planning time for a canceled goal's end.
 * @return Empty on success, otherwise why the motion failed.
 */
std::string moveWithMoveIt( rclcpp_action::Client<moveit_msgs::action::MoveGroup> &client,
                            const moveit_msgs::action::MoveGroup::Goal &goal,
                            const std::function<void()> &stop_arm,
                            const std::function<bool()> &is_canceled,
                            std::chrono::milliseconds timeout = std::chrono::seconds( 10 ) );

/// The goal's result for what switchAndMove returned.
moveit_state_server_msgs::action::GoToStoredState::Result goalResult( const std::string &failure );

} // namespace moveit_state_server

#endif // MOVEIT_STATE_SERVER__GOAL_EXECUTION_HPP_
