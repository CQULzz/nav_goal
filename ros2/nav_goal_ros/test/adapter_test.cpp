#include "nav_goal_ros/node.hpp"
#include "nav_goal_ros/msg/debug_trajectory.hpp"
#include "nav_goal_ros/msg/observation.hpp"
#include "nav_goal/observation.hpp"
#include "replay_fixtures.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>

namespace {
using namespace std::chrono_literals;
using nav_goal::kPi;
using nav_goal::Pose;
using nav_goal_ros::msg::Observation;
using Debug = nav_goal_ros::msg::DebugTrajectory;

geometry_msgs::msg::Pose2D encode(Pose p) {
  geometry_msgs::msg::Pose2D msg;
  msg.x = p.x_m;
  msg.y = p.y_m;
  msg.theta = p.yaw_rad;
  return msg;
}

class AdapterTest : public testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr adapter, sensor;
  rclcpp::Publisher<Observation>::SharedPtr input;
  rclcpp::Subscription<Debug>::SharedPtr output;
  Debug::ConstSharedPtr reply;
  const replay::Truth world{"C", 42};
  const replay::Mission mission = replay::mission("C");

  template<class Ready>
  bool wait(Ready ready) {
    const auto limit = std::chrono::steady_clock::now() + 5s;
    while (!ready() && std::chrono::steady_clock::now() < limit) executor.spin_once(10ms);
    return ready();
  }

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "/clock:=/x2_adapter_test/clock"});
    options.append_parameter_override("supports_pivot", true);
    options.append_parameter_override("rear_observation", true);
    adapter = nav_goal_ros::make_node(options);
    sensor = std::make_shared<rclcpp::Node>("valley_sensor");
    input = sensor->create_publisher<Observation>("observation", 1);
    output = sensor->create_subscription<Debug>("debug_trajectory", 1,
        [this](Debug::ConstSharedPtr msg) { reply = msg; });
    executor.add_node(adapter);
    executor.add_node(sensor);
    ASSERT_TRUE(wait([&] {
      return input->get_subscription_count() && output->get_publisher_count();
    })) << "DDS discovery timed out";
  }

  // Only the sensor sees the scene. Body mode is used at the north-facing start.
  Observation scan(Pose pose, uint8_t gear, uint64_t seq, bool body = false) {
    Observation msg;
    msg.header.frame_id = "map";
    msg.schema_version = 1;
    msg.frame_seq = seq;
    msg.pose = encode(pose);
    msg.goal = encode(mission.goal);
    msg.gear = gear;
    msg.body_coordinates = msg.body_headings = body;
    const auto now = sensor->now();
    msg.header.stamp = now;
    const auto frame = nav_goal::observe(world, pose, seq, now.seconds(), {5.3, 2 * kPi});
    for (const auto& s : frame.samples) {
      auto& cell = msg.cells.emplace_back();
      cell.x_m = body ? s.y_m - pose.y_m : s.x_m;
      cell.y_m = body ? pose.x_m - s.x_m : s.y_m;
      for (int k = 0; k < 8; ++k) {
        const int j = body ? (k + 2) % 8 : k;
        cell.scores[k] = s.terrain.cell.score[j];
        if (s.terrain.cell.precision[j] > 0) cell.known_mask |= 1u << k;
      }
      cell.hard_obstacle = s.terrain.cell.hard_obstacle;
      cell.pivot_allowed = s.terrain.pivot_allowed;
      cell.forbid_westward = s.terrain.forbid_westward;
    }
    return msg;
  }

  bool exchange(const Observation& msg) {
    reply.reset();
    input->publish(msg);
    if (!wait([&] { return reply != nullptr; })) return false;
    EXPECT_EQ(reply->header, msg.header);
    EXPECT_EQ(reply->schema_version, 1);
    EXPECT_EQ(reply->frame_seq, msg.frame_seq);
    return true;
  }
};

TEST_F(AdapterTest, ValleyC) {
  Pose pose = mission.start;
  uint8_t gear = Observation::NONE;
  for (int step = 0; step <= 14; ++step) {
    SCOPED_TRACE(step);
    ASSERT_TRUE(exchange(scan(pose, gear, step + 1)));
    EXPECT_EQ(reply->gear_in, gear);
    EXPECT_EQ(reply->gear_changed, step == 12);
    EXPECT_EQ(reply->gear_out, step < 12 ? Observation::REVERSE : Observation::FORWARD);
    EXPECT_EQ(reply->risky, step < 7);
    if (step == 14) {
      EXPECT_EQ(reply->status, Debug::REACHED);
      EXPECT_EQ(reply->action, Debug::HOLD);
      EXPECT_TRUE(reply->samples.empty());
      break;
    }
    ASSERT_EQ(reply->status, Debug::MOVE) << reply->reason;
    const bool pivot = step >= 8 && step < 12;
    EXPECT_EQ(reply->action, pivot ? Debug::PIVOT : step < 8 ? Debug::REVERSE : Debug::FORWARD);
    EXPECT_DOUBLE_EQ(reply->length_m, pivot ? 0. : 2.);
    EXPECT_NEAR(reply->delta_yaw_rad, pivot ? kPi / 4 : 0., 1e-9);
    ASSERT_GE(reply->samples.size(), 2u);
    const auto& first = reply->samples.front();
    const auto& last = reply->samples.back();
    EXPECT_NEAR(first.x, pose.x_m, 1e-8);
    EXPECT_NEAR(first.y, pose.y_m, 1e-8);
    EXPECT_NEAR(first.theta, pose.yaw_rad, 1e-9);
    EXPECT_NEAR(last.x, pose.x_m, 1e-8);
    EXPECT_NEAR(last.y, pose.y_m - reply->length_m, 1e-8);
    EXPECT_NEAR(last.theta, pose.yaw_rad + reply->delta_yaw_rad, 1e-9);
    pose = {last.x, last.y, last.theta};
    gear = reply->gear_out;
  }
  EXPECT_NEAR(pose.y_m, mission.goal.y_m, 1e-8);
  EXPECT_NEAR(std::remainder(pose.yaw_rad - mission.goal.yaw_rad, 2 * kPi), 0., 1e-9);
}

TEST_F(AdapterTest, StaleBodyScanCanBeCorrected) {
  auto msg = scan(mission.start, Observation::NONE, 1, true);
  msg.header.stamp.sec -= 2;
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::REJECTED);
  EXPECT_EQ(reply->reason, "stale");
  EXPECT_EQ(reply->map_version, 0u);
  EXPECT_TRUE(reply->samples.empty());
  msg.header.stamp = sensor->now();
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::MOVE);
  EXPECT_EQ(reply->action, Debug::REVERSE);
  EXPECT_EQ(reply->reason, "rear_frontier");
}

TEST_F(AdapterTest, MaskedBodyHeadingStops) {
  auto msg = scan(mission.start, Observation::NONE, 1, true);
  for (auto& cell : msg.cells) cell.known_mask &= 0xfe;  // Leave the positive score in place.
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::STOP);
  EXPECT_EQ(reply->reason, "invalid_pose");
  EXPECT_EQ(reply->action, Debug::HOLD);
  EXPECT_TRUE(reply->samples.empty());
}

TEST_F(AdapterTest, SimulationTimeNanoseconds) {
  using Clock = rosgraph_msgs::msg::Clock;
  auto clock = sensor->create_publisher<Clock>("/x2_adapter_test/clock", 1);
  ASSERT_TRUE(adapter->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  ASSERT_TRUE(wait([&] { return clock->get_subscription_count() > 0; }));
  Clock t;
  t.clock.sec = 11;
  t.clock.nanosec = 42;
  clock->publish(t);
  ASSERT_TRUE(wait([&] { return adapter->now().nanoseconds() == 11000000042LL; }));
  auto msg = scan(mission.start, Observation::NONE, 1);
  msg.header.stamp = t.clock;
  ++msg.header.stamp.nanosec;
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::REJECTED);
  EXPECT_EQ(reply->reason, "future");
  msg.header.stamp.sec = 10;
  msg.header.stamp.nanosec = 500000041;
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::REJECTED);
  EXPECT_EQ(reply->reason, "stale");
  ++msg.header.stamp.nanosec;
  ASSERT_TRUE(exchange(msg));
  EXPECT_EQ(reply->status, Debug::MOVE);
  EXPECT_EQ(reply->action, Debug::REVERSE);
}
}  // namespace
