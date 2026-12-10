// Exercise the shipped trees with real Nav2 control plugins; no ROS or hardware.
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/utils/shared_library.h>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
static void require(bool good, const char * message) {
  if (!good) {throw std::runtime_error(message);}
}
struct Scenario {
  int plans = 0, follows = 0, cancellations = 0;
  bool always_fail = false;
  Clock::time_point failed_at{}, cancelled_at{};
};

class Plan : public BT::SyncActionNode {
public:
  Plan(const std::string & name, const BT::NodeConfiguration & config, Scenario & scenario)
  : BT::SyncActionNode(name, config), s(scenario) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("goal"), BT::InputPort<std::string>("goals"),
      BT::InputPort<std::string>("planner_id"), BT::OutputPort<std::string>("path")};
  }
  BT::NodeStatus tick() override {
    ++s.plans;
    if (s.failed_at != Clock::time_point{}) {
      require(Clock::now() - s.failed_at >= 1950ms, "Retry did not wait two seconds");
      if (!s.always_fail) {require(s.cancellations == 1, "Old FollowPath was not cancelled before retry");}
    }
    if (s.always_fail || s.plans == 2) {
      s.failed_at = Clock::now();
      return BT::NodeStatus::FAILURE;
    }
    setOutput("path", std::string("fresh_path"));
    return BT::NodeStatus::SUCCESS;
  }
private:
  Scenario & s;
};

class Follow : public BT::StatefulActionNode {
public:
  Follow(const std::string & name, const BT::NodeConfiguration & config, Scenario & scenario)
  : BT::StatefulActionNode(name, config), s(scenario) {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("path"), BT::InputPort<std::string>("controller_id"),
      BT::InputPort<std::string>("goal_checker_id")};
  }
  BT::NodeStatus onStart() override {++s.follows; return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override {
    return s.follows > 1 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  void onHalted() override {++s.cancellations; s.cancelled_at = Clock::now();}
private:
  Scenario & s;
};

static void run(const std::string & filename, bool always_fail, bool cancel_wait = false) {
  Scenario s; s.always_fail = always_fail;
  BT::BehaviorTreeFactory factory;
  BT::SharedLibrary loader;
  for (const auto & name : {"nav2_pipeline_sequence_bt_node", "nav2_rate_controller_bt_node",
      "nav2_recovery_node_bt_node"}) {
    factory.registerFromPlugin(loader.getOSName(name));
  }
  for (const auto & id : {"ComputePathToPose", "ComputePathThroughPoses"}) {
    factory.registerBuilder<Plan>(id, [&s](const std::string & name, const BT::NodeConfiguration & config) {
        return std::make_unique<Plan>(name, config, s);
      });
  }
  factory.registerBuilder<Follow>("FollowPath", [&s](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<Follow>(name, config, s);
    });
  auto tree = factory.createTreeFromFile(std::string(RN_BT_CONFIG_DIR) + "/" + filename);
  auto status = BT::NodeStatus::RUNNING;
  const auto deadline = Clock::now() + 41s;
  while (status == BT::NodeStatus::RUNNING && Clock::now() < deadline) {
    status = tree.tickRoot();
    if (s.failed_at != Clock::time_point{} && Clock::now() - s.failed_at < 1900ms) {
      if (!always_fail) {require(s.cancellations == 1, "Follower stayed active during wait");}
      if (cancel_wait) {
        const auto before = s.plans;
        tree.haltTree();
        std::this_thread::sleep_for(2100ms);
        require(s.plans == before, "Halted recovery retried without a new goal");
        return;
      }
    }
    std::this_thread::sleep_for(10ms);
  }
  if (always_fail) {
    require(status == BT::NodeStatus::FAILURE && s.plans == 19, "Retries were not bounded to eighteen");
    require(s.follows == 0, "Follower ran without a valid plan");
  } else {
    require(status == BT::NodeStatus::SUCCESS && s.follows == 2, "Temporary plan failure did not recover");
    require(s.cancelled_at - s.failed_at < 100ms, "Follower was not halted promptly");
  }
}

int main() {
  try {
    for (const auto & file : {"navigate.xml", "navigate_through.xml"}) {
      run(file, false);
      run(file, true);
      run(file, false, true);
    }
    std::cout << "PASS: halt before wait, bounded retries, recovery, cancellation for both trees\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
