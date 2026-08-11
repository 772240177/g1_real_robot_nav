#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "g1_cmd_vel_bridge/g1_motion_client.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace g1_cmd_vel_bridge
{

class G1CmdVelBridge final : public rclcpp::Node
{
public:
  G1CmdVelBridge()
  : Node("g1_cmd_vel_bridge")
  {
    declareAndLoadParameters();
    validateParameters();

    MotionClientOptions motion_options;
    motion_options.backend = motion_backend_;
    motion_options.sdk2_network_interface = sdk2_network_interface_;
    motion_options.sdk2_domain_id = sdk2_domain_id_;
    motion_options.sdk2_enable_init = sdk2_enable_init_;
    motion_options.sdk2_enable_commands = sdk2_enable_commands_;
    motion_options.sdk2_client_timeout = sdk2_client_timeout_;
    motion_options.sdk2_command_api = sdk2_command_api_;
    motion_options.sdk2_velocity_duration = sdk2_velocity_duration_;
    motion_client_ = createMotionClient(motion_options, get_logger());
    if (!motion_client_ || !motion_client_->init()) {
      throw std::runtime_error("Failed to initialize requested G1 motion backend");
    }

    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&G1CmdVelBridge::onParameters, this, std::placeholders::_1));

    cmd_vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(10),
      std::bind(&G1CmdVelBridge::onCmdVel, this, std::placeholders::_1));
    emergency_stop_subscription_ = create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic_, rclcpp::QoS(10),
      std::bind(&G1CmdVelBridge::onEmergencyStop, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / control_rate_);
    control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&G1CmdVelBridge::onControlTimer, this));

    printSafetyConfiguration();
  }

  ~G1CmdVelBridge() override
  {
    if (motion_client_) {
      RCLCPP_WARN(get_logger(), "Bridge shutting down; sending final stop command");
      sendStopToBackend();
    }
  }

private:
  struct SafeCommand
  {
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
  };

  void declareAndLoadParameters()
  {
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    emergency_stop_topic_ =
      declare_parameter<std::string>("emergency_stop_topic", "/emergency_stop");
    motion_backend_ = declare_parameter<std::string>("motion_backend", "mock");
    sdk2_network_interface_ =
      declare_parameter<std::string>("sdk2_network_interface", "");
    sdk2_domain_id_ = declare_parameter<int>("sdk2_domain_id", 0);
    sdk2_enable_init_ = declare_parameter<bool>("sdk2_enable_init", false);
    sdk2_enable_commands_ = declare_parameter<bool>("sdk2_enable_commands", false);
    sdk2_client_timeout_ = declare_parameter<double>("sdk2_client_timeout", 2.0);
    sdk2_command_api_ = declare_parameter<std::string>("sdk2_command_api", "move");
    sdk2_velocity_duration_ =
      declare_parameter<double>("sdk2_velocity_duration", 1.0);

    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    enable_lateral_motion_ = declare_parameter<bool>("enable_lateral_motion", false);

    max_vx_ = declare_parameter<double>("max_vx", 0.10);
    min_vx_ = declare_parameter<double>("min_vx", -0.05);
    max_vy_ = declare_parameter<double>("max_vy", 0.00);
    min_vy_ = declare_parameter<double>("min_vy", 0.00);
    max_planar_speed_ = declare_parameter<double>("max_planar_speed", 0.10);
    max_wz_ = declare_parameter<double>("max_wz", 0.20);
    min_wz_ = declare_parameter<double>("min_wz", -0.20);

    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    control_rate_ = declare_parameter<double>("control_rate", 20.0);
    use_stop_move_on_timeout_ = declare_parameter<bool>("use_stop_move_on_timeout", true);
    print_debug_ = declare_parameter<bool>("print_debug", true);
  }

  void validateParameters() const
  {
    const auto finite = [](double value) {return std::isfinite(value);};
    if (cmd_vel_topic_.empty() || emergency_stop_topic_.empty()) {
      throw std::invalid_argument("Topic names must not be empty");
    }
    if (!finite(min_vx_) || !finite(max_vx_) || min_vx_ > max_vx_) {
      throw std::invalid_argument("Require finite min_vx <= max_vx");
    }
    if (!finite(min_vy_) || !finite(max_vy_) || min_vy_ > max_vy_) {
      throw std::invalid_argument("Require finite min_vy <= max_vy");
    }
    if (!finite(max_planar_speed_) || max_planar_speed_ <= 0.0) {
      throw std::invalid_argument("max_planar_speed must be positive and finite");
    }
    if (!finite(min_wz_) || !finite(max_wz_) || min_wz_ > max_wz_) {
      throw std::invalid_argument("Require finite min_wz <= max_wz");
    }
    if (!finite(cmd_timeout_) || cmd_timeout_ <= 0.0) {
      throw std::invalid_argument("cmd_timeout must be positive and finite");
    }
    if (!finite(control_rate_) || control_rate_ <= 0.0) {
      throw std::invalid_argument("control_rate must be positive and finite");
    }
    if (motion_backend_ != "mock" && motion_backend_ != "sdk2") {
      throw std::invalid_argument("motion_backend must be 'mock' or 'sdk2'");
    }
    if (sdk2_domain_id_ < 0) {
      throw std::invalid_argument("sdk2_domain_id must be non-negative");
    }
    if (!finite(sdk2_client_timeout_) || sdk2_client_timeout_ <= 0.0) {
      throw std::invalid_argument("sdk2_client_timeout must be positive and finite");
    }
    if (sdk2_command_api_ != "move" && sdk2_command_api_ != "move_continuous" &&
      sdk2_command_api_ != "set_velocity")
    {
      throw std::invalid_argument(
              "sdk2_command_api must be 'move', 'move_continuous', or 'set_velocity'");
    }
    if (!finite(sdk2_velocity_duration_) || sdk2_velocity_duration_ <= 0.0) {
      throw std::invalid_argument("sdk2_velocity_duration must be positive and finite");
    }
    if (sdk2_enable_commands_ && !sdk2_enable_init_) {
      throw std::invalid_argument(
              "sdk2_enable_commands=true requires sdk2_enable_init=true");
    }
    if (motion_backend_ == "sdk2" && sdk2_enable_init_ && sdk2_network_interface_.empty()) {
      throw std::invalid_argument(
              "sdk2_network_interface must be explicit when sdk2_enable_init=true");
    }
    if (motion_backend_ == "sdk2" && enable_motion_) {
      throw std::invalid_argument(
              "SDK2 backend must start with enable_motion=false and be armed later by an operator");
    }
  }

  void printSafetyConfiguration() const
  {
    RCLCPP_INFO(get_logger(), "G1 cmd_vel bridge safety configuration:");
    RCLCPP_INFO(
      get_logger(), "  backend=%s hardware=%s enable_motion=%s",
      motion_backend_.c_str(), motion_client_->isHardwareBackend() ? "true" : "false",
      enable_motion_ ? "true" : "false");
    if (motion_backend_ == "sdk2") {
      RCLCPP_WARN(
        get_logger(),
        "  SDK2 gates: init=%s commands=%s domain=%d interface=%s",
        sdk2_enable_init_ ? "true" : "false",
        sdk2_enable_commands_ ? "true" : "false", sdk2_domain_id_,
        sdk2_network_interface_.empty() ? "<unset>" : sdk2_network_interface_.c_str());
      RCLCPP_WARN(
        get_logger(), "  SDK2 command API: %s set_velocity_duration=%.3fs",
        sdk2_command_api_.c_str(), sdk2_velocity_duration_);
    }
    RCLCPP_INFO(
      get_logger(), "  cmd_vel=%s emergency_stop=%s timeout=%.3fs rate=%.1fHz",
      cmd_vel_topic_.c_str(), emergency_stop_topic_.c_str(), cmd_timeout_, control_rate_);
    RCLCPP_INFO(
      get_logger(),
      "  vx=[%.3f, %.3f] vy=[%.3f, %.3f] planar_speed<=%.3f wz=[%.3f, %.3f]",
      min_vx_, max_vx_, enable_lateral_motion_ ? min_vy_ : 0.0,
      enable_lateral_motion_ ? max_vy_ : 0.0, max_planar_speed_, min_wz_, max_wz_);
    if (!enable_motion_) {
      RCLCPP_WARN(
        get_logger(), "MOTION DISABLED: commands will be clamped and logged only");
    }
  }

  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & parameter : parameters) {
      const auto & name = parameter.get_name();
      if (name == "enable_motion") {
        const bool requested = parameter.as_bool();
        if (requested && emergency_stop_active_) {
          result.successful = false;
          result.reason = "Cannot enable motion while emergency stop is active";
          return result;
        }
        if (requested && motion_backend_ == "sdk2" && !sdk2_enable_commands_) {
          result.successful = false;
          result.reason =
            "Cannot enable motion while the SDK2 command gate is disabled";
          return result;
        }
      } else if (name == "print_debug") {
        continue;
      } else {
        result.successful = false;
        result.reason =
          "Only enable_motion and print_debug may change at runtime; restart for other parameters";
        return result;
      }
    }

    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "enable_motion") {
        const bool requested = parameter.as_bool();
        if (enable_motion_ && !requested) {
          RCLCPP_WARN(get_logger(), "enable_motion changed to false; stopping immediately");
          sendStopToBackend();
        }
        if (!enable_motion_ && requested) {
          // Never replay a command received while disarmed. A newly armed bridge
          // must observe a fresh cmd_vel before it can send motion.
          latest_command_ = SafeCommand{};
          received_command_ = false;
          timeout_handled_ = true;
          RCLCPP_WARN(get_logger(), "Motion armed; waiting for a fresh cmd_vel");
        }
        enable_motion_ = requested;
        RCLCPP_WARN(
          get_logger(), "enable_motion=%s (backend=%s, hardware=%s)",
          enable_motion_ ? "true" : "false", motion_backend_.c_str(),
          motion_client_->isHardwareBackend() ? "true" : "false");
      } else if (parameter.get_name() == "print_debug") {
        print_debug_ = parameter.as_bool();
      }
    }
    return result;
  }

  SafeCommand clampCommand(const geometry_msgs::msg::Twist & message) const
  {
    const auto finite_or_zero = [](double value) {
        return std::isfinite(value) ? value : 0.0;
      };
    SafeCommand command;
    command.vx = std::clamp(finite_or_zero(message.linear.x), min_vx_, max_vx_);
    command.vy = enable_lateral_motion_ ?
      std::clamp(finite_or_zero(message.linear.y), min_vy_, max_vy_) : 0.0;
    const double planar_speed = std::hypot(command.vx, command.vy);
    if (planar_speed > max_planar_speed_) {
      const double scale = max_planar_speed_ / planar_speed;
      command.vx *= scale;
      command.vy *= scale;
    }
    command.wz = std::clamp(finite_or_zero(message.angular.z), min_wz_, max_wz_);
    return command;
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    latest_command_ = clampCommand(*message);
    last_cmd_time_ = now();
    received_command_ = true;
    timeout_handled_ = false;

    if (print_debug_) {
      RCLCPP_INFO(
        get_logger(), "clamped cmd_vel: vx=%.3f vy=%.3f wz=%.3f",
        latest_command_.vx, latest_command_.vy, latest_command_.wz);
    }

    if (emergency_stop_active_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Emergency stop active; rejecting cmd_vel");
      return;
    }
    if (!enable_motion_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "enable_motion=false; command logged but not sent to backend");
    }
  }

  void onEmergencyStop(const std_msgs::msg::Bool::SharedPtr message)
  {
    if (message->data) {
      emergency_stop_active_ = true;
      RCLCPP_ERROR(get_logger(), "EMERGENCY STOP asserted; stopping and disarming motion");
      sendStopToBackend();
      if (enable_motion_) {
        const auto result = set_parameter(rclcpp::Parameter("enable_motion", false));
        if (!result.successful) {
          enable_motion_ = false;
          RCLCPP_ERROR(
            get_logger(), "Failed to update enable_motion parameter: %s", result.reason.c_str());
        }
      }
      return;
    }

    if (emergency_stop_active_) {
      emergency_stop_active_ = false;
      enable_motion_ = false;
      // Keep the externally visible parameter disarmed as well. This does not
      // re-enable motion and requires an explicit operator parameter change.
      const auto result = set_parameter(rclcpp::Parameter("enable_motion", false));
      if (!result.successful) {
        RCLCPP_ERROR(
          get_logger(), "Failed to keep enable_motion=false: %s", result.reason.c_str());
      }
      RCLCPP_WARN(
        get_logger(),
        "Emergency stop cleared; motion remains disabled until explicitly re-enabled");
    }
  }

  void onControlTimer()
  {
    if (!received_command_ || timeout_handled_) {
      return;
    }

    const double age = (now() - last_cmd_time_).seconds();
    if (age > cmd_timeout_) {
      RCLCPP_WARN(get_logger(), "cmd_vel timeout, sending stop command");
      sendStopToBackend();
      timeout_handled_ = true;
      latest_command_ = SafeCommand{};
      return;
    }

    if (emergency_stop_active_ || !enable_motion_) {
      return;
    }

    if (!motion_client_->move(
        latest_command_.vx, latest_command_.vy, latest_command_.wz, enable_motion_))
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "Motion backend rejected Move command");
    }
  }

  void sendStopToBackend()
  {
    if (!motion_client_) {
      return;
    }
    const bool success = use_stop_move_on_timeout_ ?
      motion_client_->stop(enable_motion_) :
      motion_client_->move(0.0, 0.0, 0.0, enable_motion_);
    if (!success) {
      RCLCPP_ERROR(get_logger(), "Motion backend failed to execute stop command");
    }
  }

  std::string cmd_vel_topic_;
  std::string emergency_stop_topic_;
  std::string motion_backend_;
  std::string sdk2_network_interface_;
  int sdk2_domain_id_{0};
  bool sdk2_enable_init_{false};
  bool sdk2_enable_commands_{false};
  double sdk2_client_timeout_{2.0};
  std::string sdk2_command_api_{"move"};
  double sdk2_velocity_duration_{1.0};
  bool enable_motion_{false};
  bool enable_lateral_motion_{false};
  double max_vx_{0.10};
  double min_vx_{-0.05};
  double max_vy_{0.0};
  double min_vy_{0.0};
  double max_planar_speed_{0.10};
  double max_wz_{0.20};
  double min_wz_{-0.20};
  double cmd_timeout_{0.5};
  double control_rate_{20.0};
  bool use_stop_move_on_timeout_{true};
  bool print_debug_{true};

  bool emergency_stop_active_{false};
  bool received_command_{false};
  bool timeout_handled_{false};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  SafeCommand latest_command_;

  std::unique_ptr<G1MotionClient> motion_client_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace g1_cmd_vel_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<g1_cmd_vel_bridge::G1CmdVelBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("g1_cmd_vel_bridge"), "Startup failed: %s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
