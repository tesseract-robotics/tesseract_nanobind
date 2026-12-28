#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tesseract_preview_msgs/action/preview_joint_motion.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using State = sensor_msgs::msg::JointState;
using Motion = tesseract_preview_msgs::action::PreviewJointMotion;
using Client = rclcpp_action::Client<Motion>;
using Feedback = Motion::Impl::FeedbackMessage;

// Match the Python fixture. Allow five extra seconds for a terminal reply.
constexpr auto EncoderPeriod = 50ms;
constexpr auto StartupBudget = 30s;
constexpr auto SolveBudget = 10s;
constexpr auto TransportBudget = 5s;
constexpr auto PollPeriod = EncoderPeriod / 5;
constexpr std::size_t PrerollSamples = 4;
// Room for this goal, an unrelated one, and a duplicate of each.
constexpr std::size_t FeedbackDepth = 4;

void require(bool ok, const std::string &reason) {
  if (!ok) throw std::runtime_error(reason);
}

void capture() {
  auto node = std::make_shared<rclcpp::Node>("observer");
  const auto trials = node->declare_parameter<int>("trials", 2);
  const std::filesystem::path dir = node->declare_parameter<std::string>("output", "results");
  require(trials >= 2 && std::filesystem::create_directory(dir),
          "Supply at least two trials and a new output directory");
  std::ofstream log;
  log.exceptions(std::ios::failbit | std::ios::badbit);
  log.open(dir / "results.tsv");
  auto client = rclcpp_action::create_client<Motion>(node, "preview/plan");
  // Jazzy can deliver wire feedback before the goal handle exposes its UUID.
  std::map<rclcpp_action::GoalUUID, Feedback::ConstSharedPtr> feedback;
  std::optional<rclcpp_action::GoalUUID> accepted_id;
  bool awaiting_ack = false;
  const auto topics = node->get_node_topics_interface();
  const auto action = topics->resolve_topic_name("preview/plan");
  const auto display = topics->resolve_topic_name("preview/trajectory");
  const auto feedback_qos = rclcpp::QoS(rclcpp::KeepLast(FeedbackDepth));
  auto events = node->create_subscription<Feedback>(
      action + "/_action/feedback", feedback_qos, [&](Feedback::ConstSharedPtr msg) {
        const auto &id = msg->goal_id.uuid;
        if (!awaiting_ack && accepted_id != id) return;
        auto [entry, first] = feedback.try_emplace(id, msg);
        require(feedback.size() <= FeedbackDepth, "Early feedback history exceeded");
        // Only a duplicate for our accepted goal is an error.
        if (!first) entry->second.reset();
      });
  auto encoder = node->create_publisher<State>("joint_states", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto wait = [&](auto ready, Clock::time_point deadline, const char *phase) {
    while (!ready()) {
      require(rclcpp::ok() && Clock::now() < deadline, phase);
      executor.spin_once(PollPeriod);
    }
  };
  auto disconnected = [&] {
    return node->count_publishers(display) == 1 && node->count_subscribers(display) == 0;
  };
  const auto discovery = Clock::now() + StartupBudget;
  wait([&] {
    return encoder->get_subscription_count() && events->get_publisher_count() &&
           client->action_server_is_ready() && disconnected();
  }, discovery, "Expected encoder, action and unsubscribed display");

  std::map<rclcpp::Time, State> samples;
  auto timer = node->create_wall_timer(EncoderPeriod, [&] {
    State state;
    state.name = {"joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_1"};
    state.position = {0.10, 0, 0, 0, 0, 0};
    const auto now = node->now();
    state.header.stamp = now;
    samples.emplace(now, state);
    encoder->publish(state);
  });
  wait([&] { return samples.size() >= PrerollSamples; }, discovery, "Encoder preroll timed out");

  for (int i = 0; i < trials; ++i) {
    Motion::Goal goal;
    goal.timeout.sec = SolveBudget.count();
    if (i % 2 == 0) {
      goal.joint_names = {"joint_6", "joint_5", "joint_4", "joint_3", "joint_2", "joint_1"};
      goal.positions_rad = {0.22, -0.10, 0.05, 0.15, 0.10, 0.30};
    } else {
      goal.joint_names = {"joint_3", "joint_1", "joint_5", "joint_2", "joint_6", "joint_4"};
      goal.positions_rad = {0.15, -0.30, -0.10, 0.10, 0.22, 0.05};
    }
    std::cerr << "Attempt " << i + 1 << '/' << trials << '\n';
    const auto began = Clock::now();
    const auto deadline = began + SolveBudget + TransportBudget;
    awaiting_ack = true;
    auto pending = client->async_send_goal(goal);
    wait([&] { return pending.wait_for(0s) == std::future_status::ready; },
         deadline, "Goal acknowledgement timed out");
    auto handle = pending.get();
    require(handle != nullptr, "Rejected goal");
    accepted_id = handle->get_goal_id();
    awaiting_ack = false;
    auto has_feedback = [&] {
      const auto entry = feedback.find(*accepted_id);
      if (entry == feedback.end()) return false;
      require(entry->second != nullptr, "Duplicate feedback");
      return true;
    };
    has_feedback();  // Reject duplicates already received before acknowledgement.
    auto result = client->async_get_result(handle);
    wait([&] { return result.wait_for(0s) == std::future_status::ready; },
         deadline, "Result timed out");
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - began);
    const auto reply = result.get();
    require(reply.goal_id == handle->get_goal_id() && reply.result, "Wrong result ID or no result");
    const auto &value = *reply.result;
    require(reply.code == rclcpp_action::ResultCode::SUCCEEDED && value.failure.empty(),
            "Unsuccessful action " + value.failure + " " + value.message);
    wait(has_feedback, deadline, "Missing feedback");
    require(feedback.at(reply.goal_id)->feedback.start == value.start,
            "Feedback and result disagree");
    const auto accepted = handle->get_goal_stamp();
    const rclcpp::Time start(value.start.header.stamp, RCL_ROS_TIME);
    const rclcpp::Time end(value.trajectory.header.stamp, RCL_ROS_TIME);
    require(accepted.nanoseconds() > 0 && end > accepted,
            "Expected confirmation after goal acceptance");
    require(start.nanoseconds() > 0 && samples.count(start) && samples.at(start) == value.start &&
            end > start && samples.count(end) &&
            samples.at(end).header.stamp == value.trajectory.header.stamp,
            "Unobserved start or confirmation");
    require(disconnected(), "Expected display disconnected");
    samples.erase(samples.begin(), samples.lower_bound(end));

    const auto uid = rclcpp_action::to_string(reply.goal_id);
    feedback.clear();
    accepted_id.reset();
    rclcpp::SerializedMessage data;
    rclcpp::Serialization<Motion::Result>().serialize_message(&value, &data);
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(dir / (uid + ".cdr"), std::ios::binary);
    out.write(reinterpret_cast<const char *>(data.get_rcl_serialized_message().buffer), data.size());
    out.close();
    log << uid << '\t' << elapsed.count() << std::endl;
  }
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    capture();
  } catch (const std::exception &error) {
    std::cerr << "Capture failed: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
