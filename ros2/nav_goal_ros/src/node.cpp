#include "nav_goal_ros/node.hpp"
#include "nav_goal_ros/adapter.hpp"
#include "nav_goal_ros/msg/debug_trajectory.hpp"
#include "nav_goal_ros/msg/observation.hpp"

namespace nav_goal_ros {
namespace {
using msg::Observation;
using Debug = msg::DebugTrajectory;
using nav_goal::Action;
using nav_goal::Gear;
using nav_goal::NavigationStatus;

Input decode(const Observation& msg) {
  Input f;
  f.schema_version = msg.schema_version;
  f.frame_id = msg.header.frame_id;
  f.sec = msg.header.stamp.sec;
  f.nanosec = msg.header.stamp.nanosec;
  f.frame_seq = msg.frame_seq;
  f.pose = {msg.pose.x, msg.pose.y, msg.pose.theta};
  f.goal = {msg.goal.x, msg.goal.y, msg.goal.theta};
  f.gear = msg.gear;
  f.body_coordinates = msg.body_coordinates;
  f.body_headings = msg.body_headings;
  f.cells.reserve(msg.cells.size());
  for (const auto& z : msg.cells)
    f.cells.push_back({z.x_m, z.y_m, z.scores, z.known_mask, z.hard_obstacle,
                       z.pivot_allowed, z.forbid_westward});
  return f;
}

Debug encode(const Observation& msg, const Result& result) {
  const auto& d = result.decision;
  Debug out;
  out.header = msg.header;
  out.frame_seq = msg.frame_seq;
  out.map_version = d.version;
  out.reason = d.reason;
  out.risky = d.risky;
  out.gear_in = out.gear_out = msg.gear;
  if (!result.accepted) {
    out.status = Debug::REJECTED;
  } else if (d.status != NavigationStatus::Move) {
    out.status = d.status == NavigationStatus::Reached ? Debug::REACHED : Debug::STOP;
  } else {
    const auto& segment = d.local.segments.front();
    const auto& cmd = segment.primitive;
    out.status = Debug::MOVE;
    out.action = cmd.action == Action::Forward ? Debug::FORWARD :
                 cmd.action == Action::Reverse ? Debug::REVERSE : Debug::PIVOT;
    out.gear_out = d.local.gear_out == Gear::None ? Observation::NONE :
                   d.local.gear_out == Gear::Forward ? Observation::FORWARD : Observation::REVERSE;
    out.gear_changed = d.local.cost.switches != 0;
    out.length_m = cmd.length_m;
    out.delta_yaw_rad = cmd.delta_yaw_rad;
    out.samples.reserve(segment.samples.size());
    for (auto p : segment.samples) {
      auto& sample = out.samples.emplace_back();
      sample.x = p.x_m;
      sample.y = p.y_m;
      sample.theta = p.yaw_rad;
    }
  }
  return out;
}

class DebugNode final : public rclcpp::Node {
 public:
  explicit DebugNode(const rclcpp::NodeOptions& options)
      : Node("nav_goal_debug", options), adapter_(settings()) {
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    debug_ = create_publisher<Debug>("debug_trajectory", qos);
    input_ = create_subscription<Observation>("observation", qos,
        [this](Observation::ConstSharedPtr msg) {
          const auto result = adapter_.step(decode(*msg), now().nanoseconds());
          debug_->publish(encode(*msg, result));
        });
  }

 private:
  Config settings() {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.read_only = true;
    return {declare_parameter<std::int64_t>("max_age_ms", 500, desc),
            declare_parameter<bool>("supports_pivot", false, desc),
            declare_parameter<bool>("rear_observation", false, desc)};
  }

  Adapter adapter_;
  rclcpp::Publisher<Debug>::SharedPtr debug_;
  rclcpp::Subscription<Observation>::SharedPtr input_;
};
}  // namespace

rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions& options) {
  return std::make_shared<DebugNode>(options);
}

}  // namespace nav_goal_ros
