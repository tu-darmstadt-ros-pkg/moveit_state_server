#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_state_server/goal_execution.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using controller_manager_msgs::srv::ListControllers;
using controller_manager_msgs::srv::SwitchController;
using moveit_state_server::controllersForMotion;
using moveit_state_server::goalResult;
using moveit_state_server::moveWithMoveIt;
using moveit_state_server::switchAndMove;
using Names = std::vector<std::string>;

const Names kGripper = { "gripper_servo_joint" };
const auto kNotCanceled = [] { return false; };
const auto kCanceled = [] { return true; };

TEST( ControllersForMotion, AnArmMotionLeavesTheGripperControllerAlone )
{
  const Names arm = { "arm_joint_1", "arm_joint_2" };
  // A stored joint state holds every joint of /joint_states, the gripper's too
  EXPECT_EQ( controllersForMotion( arm, { "arm_joint_1", "arm_joint_2", "gripper_servo_joint" },
                                   kGripper ),
             Names{ "arm_trajectory_controller" } );
}

TEST( ControllersForMotion, AGripperJointInTheMotionNeedsTheGripperController )
{
  const Names arm_with_gripper = { "arm_joint_1", "gripper_servo_joint" };
  EXPECT_EQ(
      controllersForMotion( arm_with_gripper, { "arm_joint_1", "gripper_servo_joint" }, kGripper ),
      ( Names{ "arm_trajectory_controller", "gripper_trajectory_controller" } ) );
  EXPECT_EQ( controllersForMotion( arm_with_gripper, { "arm_joint_1" }, kGripper ),
             Names{ "arm_trajectory_controller" } );
}

TEST( ControllersForMotion, TheGripperJointsAreConfigurable )
{
  const Names arm_with_gripper = { "arm_joint_1", "finger_joint" };
  EXPECT_EQ( controllersForMotion( arm_with_gripper, arm_with_gripper, { "finger_joint" } ),
             ( Names{ "arm_trajectory_controller", "gripper_trajectory_controller" } ) );
}

// A controller manager that answers every switch with a fixed verdict, or not at all
class SwitchAndMoveTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>( "switch_and_move_test" );
    // force_auto lets the orchestrator send the switch without planning it
    cm_node_ = std::make_shared<rclcpp::Node>( "controller_manager" );
    cm_node_->declare_parameter( "capabilities", std::vector<std::string>{ "force_auto" } );
    list_service_ = cm_node_->create_service<ListControllers>(
        "~/list_controllers",
        []( const ListControllers::Request::SharedPtr, ListControllers::Response::SharedPtr ) { } );
    service_ = cm_node_->create_service<SwitchController>(
        "~/switch_controller", [this]( const std::shared_ptr<rmw_request_id_t> header,
                                       const std::shared_ptr<SwitchController::Request> ) {
          if ( silent_ )
            return;
          SwitchController::Response response;
          response.ok = accept_;
          response.message = accept_ ? "" : "e-stop engaged";
          service_->send_response( *header, response );
        } );
    executor_.add_node( node_ );
    executor_.add_node( cm_node_ );
    spinner_ = std::thread( [this] { executor_.spin(); } );
    orchestrator_ = std::make_unique<controller_orchestrator::ControllerOrchestrator>( node_ );
    const auto probe =
        node_->create_client<SwitchController>( "controller_manager/switch_controller" );
    ASSERT_TRUE( probe->wait_for_service( std::chrono::seconds( 5 ) ) );
  }

  void TearDown() override
  {
    orchestrator_.reset();
    executor_.cancel();
    spinner_.join();
  }

  std::atomic<bool> accept_{ true };
  std::atomic<bool> silent_{ false };
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr cm_node_;
  rclcpp::Service<ListControllers>::SharedPtr list_service_;
  rclcpp::Service<SwitchController>::SharedPtr service_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spinner_;
  std::unique_ptr<controller_orchestrator::ControllerOrchestrator> orchestrator_;
};

TEST_F( SwitchAndMoveTest, ARefusedSwitchAbortsWithTheReasonAndDoesNotMove )
{
  accept_ = false;
  bool moved = false;
  const std::string message = switchAndMove(
      *orchestrator_, { "arm_trajectory_controller" },
      [&] {
        moved = true;
        return "";
      },
      kNotCanceled );
  EXPECT_FALSE( moved );
  EXPECT_EQ( message, "Controller switch failed: e-stop engaged" );
}

TEST_F( SwitchAndMoveTest, AGoalCanceledDuringTheSwitchDoesNotMove )
{
  bool moved = false;
  const std::string message = switchAndMove(
      *orchestrator_, { "arm_trajectory_controller" },
      [&] {
        moved = true;
        return "";
      },
      kCanceled );
  EXPECT_FALSE( moved );
  EXPECT_EQ( message, "Canceled" );
}

TEST_F( SwitchAndMoveTest, AnAcceptedSwitchMoves )
{
  bool moved = false;
  EXPECT_EQ( switchAndMove(
                 *orchestrator_, { "arm_trajectory_controller" },
                 [&] {
                   moved = true;
                   return "";
                 },
                 kNotCanceled ),
             "" );
  EXPECT_TRUE( moved );
  EXPECT_EQ( switchAndMove(
                 *orchestrator_, { "arm_trajectory_controller" }, [] { return "Motion failed"; },
                 kNotCanceled ),
             "Motion failed" );
}

// A destroyed orchestrator never calls back, so the goal thread must not wait for it for good
TEST_F( SwitchAndMoveTest, ASwitchThatNeverAnswersAbortsWithoutMoving )
{
  silent_ = true;
  std::thread destroy( [this] {
    std::this_thread::sleep_for( std::chrono::milliseconds( 200 ) );
    orchestrator_.reset();
  } );
  bool moved = false;
  const auto start = std::chrono::steady_clock::now();
  const std::string message = switchAndMove(
      *orchestrator_, { "arm_trajectory_controller" },
      [&] {
        moved = true;
        return "";
      },
      kNotCanceled, 1 );
  destroy.join();
  EXPECT_FALSE( moved );
  EXPECT_EQ( message, "Controller switch failed: no answer within 3 s" );
  EXPECT_LT( std::chrono::steady_clock::now() - start, std::chrono::seconds( 4 ) );
}

// A move_group whose goals run until they are canceled, or end at once
class MoveWithMoveItTest : public ::testing::Test
{
protected:
  using MoveGroup = moveit_msgs::action::MoveGroup;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveGroup>;

  void SetUp() override
  {
    client_node_ = std::make_shared<rclcpp::Node>( "move_with_moveit_test" );
    server_node_ = std::make_shared<rclcpp::Node>( "fake_move_group" );
    client_ = rclcpp_action::create_client<MoveGroup>( client_node_, "test_move_action" );
    server_ = rclcpp_action::create_server<MoveGroup>(
        server_node_, "test_move_action",
        [this]( const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveGroup::Goal> ) {
          ++goals_;
          std::this_thread::sleep_for( answer_delay_.load() );
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        []( std::shared_ptr<GoalHandle> ) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this]( std::shared_ptr<GoalHandle> goal_handle ) {
          planning_ = std::thread( [this, goal_handle] { plan( *goal_handle ); } );
        } );
    executor_.add_node( client_node_ );
    executor_.add_node( server_node_ );
    spinner_ = std::thread( [this] { executor_.spin(); } );
    ASSERT_TRUE( client_->wait_for_action_server( std::chrono::seconds( 5 ) ) );
  }

  void TearDown() override
  {
    shutdown_ = true;
    if ( planning_.joinable() )
      planning_.join();
    executor_.cancel();
    spinner_.join();
  }

  // Like move_group, this one notices a cancel only after planning
  void plan( GoalHandle &goal_handle )
  {
    const auto result = std::make_shared<MoveGroup::Result>();
    while ( runs_until_canceled_ && !goal_handle.is_canceling() && !shutdown_ )
      std::this_thread::sleep_for( std::chrono::milliseconds( 1 ) );
    if ( !goal_handle.is_canceling() ) {
      succeeds_ ? goal_handle.succeed( result ) : goal_handle.abort( result );
      return;
    }
    std::this_thread::sleep_for( std::chrono::milliseconds( 200 ) );
    canceled_goal_ended_ = true;
    goal_handle.canceled( result );
  }

  const std::function<void()> stop_arm_ = [this] { arm_stopped_before_end_ = !canceled_goal_ended_; };
  std::atomic<bool> arm_stopped_before_end_{ false };
  std::atomic<int> goals_{ 0 };
  std::atomic<std::chrono::milliseconds> answer_delay_{ std::chrono::milliseconds( 0 ) };
  std::atomic<bool> runs_until_canceled_{ true };
  std::atomic<bool> succeeds_{ true };
  std::atomic<bool> canceled_goal_ended_{ false };
  std::atomic<bool> shutdown_{ false };
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Node::SharedPtr server_node_;
  rclcpp_action::Client<MoveGroup>::SharedPtr client_;
  rclcpp_action::Server<MoveGroup>::SharedPtr server_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spinner_;
  std::thread planning_;
};

TEST_F( MoveWithMoveItTest, ReportsHowTheMotionEnded )
{
  runs_until_canceled_ = false;
  EXPECT_EQ( moveWithMoveIt( *client_, MoveGroup::Goal(), stop_arm_, kNotCanceled ), "" );
  planning_.join();
  succeeds_ = false;
  EXPECT_EQ( moveWithMoveIt( *client_, MoveGroup::Goal(), stop_arm_, kNotCanceled ),
             "Motion failed" );
}

// A new goal before the end of the canceled one crashes move_group
TEST_F( MoveWithMoveItTest, ACancelDuringPlanningCancelsTheGoalAndWaitsForItsEnd )
{
  MoveGroup::Goal goal;
  goal.request.allowed_planning_time = 5.0;
  // The fake needs 200 ms to end the goal, more than the timeout but less than the planning time
  EXPECT_EQ( moveWithMoveIt(
                 *client_, goal, stop_arm_, [this] { return goals_ > 0; },
                 std::chrono::milliseconds( 100 ) ),
             "Canceled" );
  EXPECT_TRUE( canceled_goal_ended_ );
  // A dead move_group never ends the goal, so the arm must not wait for that
  EXPECT_TRUE( arm_stopped_before_end_ );
}

TEST_F( MoveWithMoveItTest, AnAlreadyCanceledGoalIsNotSent )
{
  EXPECT_EQ( moveWithMoveIt( *client_, MoveGroup::Goal(), stop_arm_, kCanceled ), "Canceled" );
  EXPECT_EQ( goals_, 0 );
}

TEST_F( MoveWithMoveItTest, AGoalAcceptedAfterTheTimeoutIsCanceled )
{
  answer_delay_ = std::chrono::milliseconds( 300 );
  EXPECT_EQ( moveWithMoveIt( *client_, MoveGroup::Goal(), stop_arm_, kNotCanceled,
                             std::chrono::milliseconds( 50 ) ),
             "MoveIt did not answer" );
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds( 5 );
  while ( !canceled_goal_ended_ && std::chrono::steady_clock::now() < deadline )
    std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
  EXPECT_TRUE( canceled_goal_ended_ );
}

TEST( GoalResult, ReportsSuccessAndTheFailure )
{
  EXPECT_EQ( goalResult( "" ).success, 1 );
  EXPECT_EQ( goalResult( "" ).message, "" );
  const auto failed = goalResult( "Controller switch failed: e-stop engaged" );
  EXPECT_EQ( failed.success, 0 );
  EXPECT_EQ( failed.message, "Controller switch failed: e-stop engaged" );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  rclcpp::init( argc, argv );
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
