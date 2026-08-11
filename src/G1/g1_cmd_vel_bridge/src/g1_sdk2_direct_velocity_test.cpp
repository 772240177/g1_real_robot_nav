#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unitree/robot/channel/channel_factory.hpp"
#include "unitree/robot/g1/loco/g1_loco_client.hpp"

namespace g1_cmd_vel_bridge
{

class G1Sdk2DirectVelocityTest final : public rclcpp::Node
{
public:
  G1Sdk2DirectVelocityTest()
  : Node("g1_sdk2_direct_velocity_test")
  {
    network_interface_ =
      declare_parameter<std::string>("network_interface", "enp129s0");
    domain_id_ = declare_parameter<int>("domain_id", 0);
    vx_ = declare_parameter<double>("vx", 0.10);
    vy_ = declare_parameter<double>("vy", 0.0);
    omega_ = declare_parameter<double>("omega", 0.0);
    duration_ = declare_parameter<double>("duration", 2.0);
    client_timeout_ = declare_parameter<double>("client_timeout", 2.0);
    enable_motion_ = declare_parameter<bool>("enable_motion", false);

    validateParameters();
    if (enable_motion_) {
      throw std::invalid_argument(
              "Startup with enable_motion=true is forbidden; start disarmed and arm explicitly");
    }

    unitree::robot::ChannelFactory::Instance()->Init(domain_id_, network_interface_);
    client_ = std::make_unique<unitree::robot::g1::LocoClient>();
    client_->Init();
    client_->SetTimeout(static_cast<float>(client_timeout_));
    initialized_ = true;

    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(
        &G1Sdk2DirectVelocityTest::onParameters, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&G1Sdk2DirectVelocityTest::onTimer, this));

    RCLCPP_WARN(
      get_logger(),
      "DIRECT SDK2 TEST DISARMED: interface=%s domain=%d vx=%.3f vy=%.3f "
      "omega=%.3f duration=%.3fs",
      network_interface_.c_str(), domain_id_, vx_, vy_, omega_, duration_);
    RCLCPP_WARN(
      get_logger(),
      "No /cmd_vel subscription exists. Explicitly set enable_motion=true for one test only.");
  }

  ~G1Sdk2DirectVelocityTest() override
  {
    if (initialized_ && client_) {
      const int32_t result = client_->StopMove();
      RCLCPP_WARN(
        get_logger(), "[DIRECT StopMove SENT] ret=%d reason=node_shutdown", result);
    }
  }

private:
  void validateParameters() const
  {
    const auto finite = [](double value) {return std::isfinite(value);};
    if (network_interface_.empty()) {
      throw std::invalid_argument("network_interface must be explicit and non-empty");
    }
    if (domain_id_ < 0) {
      throw std::invalid_argument("domain_id must be non-negative");
    }
    if (!finite(vx_) || vx_ < 0.0 || vx_ > 0.10) {
      throw std::invalid_argument("vx must be within [0.0, 0.10] m/s");
    }
    if (!finite(vy_) || std::abs(vy_) > 1e-9) {
      throw std::invalid_argument("vy must remain exactly 0.0");
    }
    if (!finite(omega_) || std::abs(omega_) > 0.10) {
      throw std::invalid_argument("omega magnitude must not exceed 0.10 rad/s");
    }
    if (!finite(duration_) || duration_ <= 0.0 || duration_ > 2.0) {
      throw std::invalid_argument("duration must be within (0.0, 2.0] seconds");
    }
    if (!finite(client_timeout_) || client_timeout_ <= 0.0) {
      throw std::invalid_argument("client_timeout must be positive and finite");
    }
  }

  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    bool requested_enable_motion = enable_motion_;

    for (const auto & parameter : parameters) {
      if (parameter.get_name() != "enable_motion") {
        result.successful = false;
        result.reason =
          "Only enable_motion may change at runtime; restart to change test values";
        return result;
      }

      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        result.successful = false;
        result.reason = "enable_motion must be a boolean";
        return result;
      }

      requested_enable_motion = parameter.as_bool();
      if (requested_enable_motion && test_started_) {
        result.successful = false;
        result.reason = "The one-shot direct velocity test has already run; restart disarmed";
        return result;
      }
    }

    if (!requested_enable_motion && test_active_) {
      stopNow("enable_motion_false");
    }
    enable_motion_ = requested_enable_motion;
    RCLCPP_WARN(
      get_logger(), "Direct test enable_motion=%s",
      enable_motion_ ? "true" : "false");
    return result;
  }

  void onTimer()
  {
    const auto now = std::chrono::steady_clock::now();
    if (test_active_) {
      if (now >= stop_deadline_) {
        stopNow("duration_plus_0.2s_elapsed");
        disarmAfterTest();
      }
      return;
    }

    if (!enable_motion_ || test_started_) {
      return;
    }

    test_started_ = true;
    const int32_t result = client_->SetVelocity(
      static_cast<float>(vx_), static_cast<float>(vy_), static_cast<float>(omega_),
      static_cast<float>(duration_));
    RCLCPP_WARN(
      get_logger(),
      "[DIRECT SetVelocity SENT] vx=%.3f vy=%.3f omega=%.3f duration=%.3f ret=%d",
      vx_, vy_, omega_, duration_, result);

    if (result != 0) {
      RCLCPP_ERROR(get_logger(), "Direct SetVelocity failed with code %d", result);
      stopNow("set_velocity_failed");
      disarmAfterTest();
      return;
    }

    test_active_ = true;
    stop_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(duration_ + 0.2));
  }

  void stopNow(const char * reason)
  {
    if (!initialized_ || !client_) {
      return;
    }
    const int32_t result = client_->StopMove();
    RCLCPP_WARN(
      get_logger(), "[DIRECT StopMove SENT] ret=%d reason=%s", result, reason);
    if (result != 0) {
      RCLCPP_ERROR(get_logger(), "Direct StopMove failed with code %d", result);
    }
    test_active_ = false;
  }

  void disarmAfterTest()
  {
    enable_motion_ = false;
    const auto result = set_parameter(rclcpp::Parameter("enable_motion", false));
    if (!result.successful) {
      RCLCPP_ERROR(
        get_logger(), "Failed to restore enable_motion=false: %s", result.reason.c_str());
    }
    RCLCPP_WARN(get_logger(), "One-shot direct velocity test complete; motion is disarmed");
  }

  std::string network_interface_;
  int domain_id_{0};
  double vx_{0.10};
  double vy_{0.0};
  double omega_{0.0};
  double duration_{2.0};
  double client_timeout_{2.0};
  bool enable_motion_{false};
  bool initialized_{false};
  bool test_started_{false};
  bool test_active_{false};
  std::chrono::steady_clock::time_point stop_deadline_;

  std::unique_ptr<unitree::robot::g1::LocoClient> client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;
};

}  // namespace g1_cmd_vel_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<g1_cmd_vel_bridge::G1Sdk2DirectVelocityTest>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("g1_sdk2_direct_velocity_test"),
      "Startup failed: %s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
