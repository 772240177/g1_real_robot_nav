#ifndef G1_CMD_VEL_BRIDGE__G1_MOTION_CLIENT_HPP_
#define G1_CMD_VEL_BRIDGE__G1_MOTION_CLIENT_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/logger.hpp"

namespace g1_cmd_vel_bridge
{

struct MotionClientOptions
{
  std::string backend{"mock"};
  std::string sdk2_network_interface;
  int32_t sdk2_domain_id{0};
  bool sdk2_enable_init{false};
  bool sdk2_enable_commands{false};
  double sdk2_client_timeout{2.0};
  std::string sdk2_command_api{"move"};
  double sdk2_velocity_duration{1.0};
};

class G1MotionClient
{
public:
  virtual ~G1MotionClient() = default;

  virtual bool init() = 0;
  virtual bool move(double vx, double vy, double vyaw, bool command_authorized) = 0;
  virtual bool stop(bool command_authorized) = 0;
  virtual bool isHardwareBackend() const = 0;
};

// The sdk2 backend remains a non-hardware dry-run unless SDK initialization and
// command transmission are both explicitly enabled.
std::unique_ptr<G1MotionClient> createMotionClient(
  const MotionClientOptions & options,
  const rclcpp::Logger & logger);

}  // namespace g1_cmd_vel_bridge

#endif  // G1_CMD_VEL_BRIDGE__G1_MOTION_CLIENT_HPP_
