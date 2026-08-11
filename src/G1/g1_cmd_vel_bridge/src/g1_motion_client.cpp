#include "g1_cmd_vel_bridge/g1_motion_client.hpp"

#include <cstdint>
#include <exception>
#include <memory>
#include <string>

#include "rclcpp/logging.hpp"

#ifdef G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#endif

namespace g1_cmd_vel_bridge
{
namespace
{

class MockG1MotionClient final : public G1MotionClient
{
public:
  explicit MockG1MotionClient(const rclcpp::Logger & logger)
  : logger_(logger)
  {
  }

  bool init() override
  {
    RCLCPP_INFO(logger_, "Mock G1 motion client initialized; no hardware commands can be sent");
    return true;
  }

  bool move(double vx, double vy, double vyaw, bool command_authorized) override
  {
    (void)command_authorized;
    RCLCPP_INFO(
      logger_, "[MOCK Move] vx=%.3f vy=%.3f vyaw=%.3f", vx, vy, vyaw);
    return true;
  }

  bool stop(bool command_authorized) override
  {
    (void)command_authorized;
    RCLCPP_WARN(logger_, "[MOCK StopMove] stop requested");
    return true;
  }

  bool isHardwareBackend() const override
  {
    return false;
  }

private:
  rclcpp::Logger logger_;
};

class Sdk2G1MotionClient final : public G1MotionClient
{
public:
  Sdk2G1MotionClient(const MotionClientOptions & options, const rclcpp::Logger & logger)
  : options_(options), logger_(logger)
  {
  }

  bool init() override
  {
    if (!options_.sdk2_enable_init) {
      RCLCPP_WARN(
        logger_,
        "SDK2 DRY-RUN: sdk2_enable_init=false; ChannelFactory and LocoClient are not created");
      return true;
    }

#ifndef G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2
    RCLCPP_ERROR(
      logger_,
      "sdk2_enable_init=true requested, but this binary was built without Unitree SDK2 support");
    return false;
#else
    if (options_.sdk2_network_interface.empty()) {
      RCLCPP_ERROR(
        logger_, "sdk2_network_interface must be explicit before SDK2 initialization");
      return false;
    }

    try {
      unitree::robot::ChannelFactory::Instance()->Init(
        options_.sdk2_domain_id, options_.sdk2_network_interface);
      client_ = std::make_unique<unitree::robot::g1::LocoClient>();
      client_->Init();
      client_->SetTimeout(static_cast<float>(options_.sdk2_client_timeout));
      initialized_ = true;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger_, "Unitree SDK2 initialization threw: %s", error.what());
      return false;
    } catch (...) {
      RCLCPP_ERROR(logger_, "Unitree SDK2 initialization threw an unknown exception");
      return false;
    }

    RCLCPP_WARN(
      logger_, "Unitree SDK2 transport initialized: domain=%d interface=%s commands=%s",
      options_.sdk2_domain_id, options_.sdk2_network_interface.c_str(),
      options_.sdk2_enable_commands ? "ENABLED" : "BLOCKED");
    if (!options_.sdk2_enable_commands) {
      RCLCPP_WARN(
        logger_, "SDK2 command gate is closed; Move and StopMove will remain dry-run only");
    }
    return true;
#endif
  }

  bool move(double vx, double vy, double vyaw, bool command_authorized) override
  {
    if (!options_.sdk2_enable_commands) {
      RCLCPP_INFO(
        logger_,
        "[SDK2 COMMAND DISABLED] Move blocked; vx=%.3f vy=%.3f vyaw=%.3f; no RPC sent",
        vx, vy, vyaw);
      return true;
    }
    if (!command_authorized) {
      RCLCPP_WARN(
        logger_, "[SDK2 ROS MOTION DISABLED] Move blocked by enable_motion=false; no RPC sent");
      return true;
    }
    if (!initialized_) {
      RCLCPP_ERROR(logger_, "SDK2 Move rejected because the client is not initialized");
      return false;
    }

#ifdef G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2
    int32_t result = 0;
    float effective_duration = 1.0f;
    if (options_.sdk2_command_api == "move") {
      result = client_->Move(
        static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
    } else if (options_.sdk2_command_api == "move_continuous") {
      effective_duration = 864000.0f;
      result = client_->Move(
        static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw), true);
    } else {
      effective_duration = static_cast<float>(options_.sdk2_velocity_duration);
      result = client_->SetVelocity(
        static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw),
        effective_duration);
    }
    RCLCPP_INFO(
      logger_,
      "[SDK2 Move SENT] vx=%.3f vy=%.3f vyaw=%.3f ret=%d api=%s duration=%.3f",
      vx, vy, vyaw, result, options_.sdk2_command_api.c_str(), effective_duration);
    if (result != 0) {
      RCLCPP_ERROR(
        logger_, "G1 SDK2 command API '%s' failed with code %d",
        options_.sdk2_command_api.c_str(), result);
      return false;
    }
    return true;
#else
    return false;
#endif
  }

  bool stop(bool command_authorized) override
  {
    if (!options_.sdk2_enable_commands) {
      RCLCPP_WARN(
        logger_, "[SDK2 COMMAND DISABLED] StopMove blocked; no RPC sent");
      return true;
    }
    if (!command_authorized) {
      RCLCPP_WARN(
        logger_,
        "[SDK2 ROS MOTION DISABLED] StopMove blocked by enable_motion=false; no RPC sent");
      return true;
    }
    if (!initialized_) {
      RCLCPP_ERROR(logger_, "SDK2 StopMove rejected because the client is not initialized");
      return false;
    }

#ifdef G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2
    const int32_t result = client_->StopMove();
    RCLCPP_WARN(logger_, "[SDK2 StopMove SENT] ret=%d", result);
    if (result != 0) {
      RCLCPP_ERROR(logger_, "G1 LocoClient::StopMove failed with code %d", result);
      return false;
    }
    return true;
#else
    return false;
#endif
  }

  bool isHardwareBackend() const override
  {
    return initialized_ && options_.sdk2_enable_commands;
  }

private:
  MotionClientOptions options_;
  rclcpp::Logger logger_;
  bool initialized_{false};
#ifdef G1_CMD_VEL_BRIDGE_HAS_UNITREE_SDK2
  std::unique_ptr<unitree::robot::g1::LocoClient> client_;
#endif
};

}  // namespace

std::unique_ptr<G1MotionClient> createMotionClient(
  const MotionClientOptions & options,
  const rclcpp::Logger & logger)
{
  if (options.backend == "mock") {
    return std::make_unique<MockG1MotionClient>(logger);
  }

  if (options.backend == "sdk2") {
    return std::make_unique<Sdk2G1MotionClient>(options, logger);
  }

  if (options.backend == "sdk") {
    RCLCPP_ERROR(logger, "motion_backend='sdk' is obsolete; use explicit value 'sdk2'");
    return nullptr;
  }

  RCLCPP_ERROR(
    logger, "Unknown motion_backend '%s'; supported values: mock, sdk2",
    options.backend.c_str());
  return nullptr;
}

}  // namespace g1_cmd_vel_bridge
