#include "RobotDriverFake.h"

#include <mc_rtc/Configuration.h>

#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <thread>

namespace robot_interface
{

namespace
{

// Always throw standard exception types: the loader may unload this library
// while the exception unwinds, and a type defined here would go with it.
[[noreturn]] void reject(const std::string & config_path, const std::string & reason)
{
  throw std::runtime_error("RobotDriverFake: invalid config '" + config_path + "': " + reason);
}

void checkSize(const char * command, const std::vector<double> & values, size_t joints)
{
  if(values.size() != joints)
  {
    throw std::invalid_argument(std::string("RobotDriverFake: ") + command + " got " + std::to_string(values.size())
                                + " values, expected " + std::to_string(joints));
  }
}

} // namespace

RobotDriverFake::RobotDriverFake(const std::string & config_path)
{
  if(config_path.empty())
  {
    throw std::runtime_error("RobotDriverFake: robot_interface.config_path is required");
  }
  if(!std::filesystem::is_regular_file(config_path)) reject(config_path, "file not found");

  mc_rtc::Configuration config;
  std::string error;
  try
  {
    config = mc_rtc::Configuration(config_path);
  }
  catch(const std::exception & e)
  {
    error = e.what();
  }
  if(!error.empty()) reject(config_path, error);
  if(!config.has("joints")) reject(config_path, "'joints' is required");

  int joints = 0;
  try
  {
    joints = config("joints");
    q_ = config("q0", std::vector<double>(static_cast<size_t>(std::max(joints, 0)), 0.0));
    period_ = config("period", 0.001);
    report_velocities_ = config("report_velocities", false);
    report_torques_ = config("report_torques", false);
  }
  catch(const std::exception & e)
  {
    error = e.what();
  }
  if(!error.empty()) reject(config_path, error);

  if(joints <= 0) reject(config_path, "'joints' must be positive, got " + std::to_string(joints));
  if(q_.size() != static_cast<size_t>(joints))
  {
    reject(config_path, "'q0' has " + std::to_string(q_.size()) + " values, expected " + std::to_string(joints));
  }
  if(period_ <= 0.0) reject(config_path, "'period' must be positive, got " + std::to_string(period_));

  qd_.assign(q_.size(), 0.0);
  tau_.assign(q_.size(), 0.0);
}

void RobotDriverFake::sync()
{
  const auto period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(period_));
  const auto now = std::chrono::steady_clock::now();
  if(next_tick_ == std::chrono::steady_clock::time_point{})
  {
    next_tick_ = now + period;
    return;
  }
  std::this_thread::sleep_until(next_tick_);
  // Skip the ticks missed by a slow caller instead of bursting to catch up
  const auto after = std::chrono::steady_clock::now();
  do
  {
    next_tick_ += period;
  } while(next_tick_ <= after);
}

std::vector<double> RobotDriverFake::getActualQ()
{
  return q_;
}

std::vector<double> RobotDriverFake::getActualQd()
{
  if(!report_velocities_) return {};
  return qd_;
}

std::vector<double> RobotDriverFake::getJointTorques()
{
  if(!report_torques_) return {};
  return tau_;
}

void RobotDriverFake::servoJ(const std::vector<double> & q)
{
  checkSize("servoJ", q, q_.size());
  for(size_t i = 0; i < q_.size(); ++i) qd_[i] = (q[i] - q_[i]) / period_;
  q_ = q;
}

void RobotDriverFake::speedJ(const std::vector<double> & alpha)
{
  checkSize("speedJ", alpha, q_.size());
  for(size_t i = 0; i < q_.size(); ++i) q_[i] += alpha[i] * period_;
  qd_ = alpha;
}

void RobotDriverFake::tauJ(const std::vector<double> & tau)
{
  checkSize("tauJ", tau, q_.size());
  tau_ = tau;
  qd_.assign(q_.size(), 0.0);
}

} // namespace robot_interface

ROBOT_DRIVER_EXPORT_ABI_VERSION()

extern "C"
{
  void ROBOT_DRIVER_PLUGIN(std::vector<std::string> & classes)
  {
    classes.push_back("RobotDriverFake");
  }

  robot_interface::RobotDriver * create(const std::string & /*name*/,
                                        const std::string & /*ip*/,
                                        const uint16_t & /*port*/,
                                        const std::string & config_path,
                                        const std::vector<robot_interface::GripperInfo> & /*grippers*/)
  {
    return new robot_interface::RobotDriverFake(config_path);
  }

  void destroy(robot_interface::RobotDriver * ptr)
  {
    delete ptr;
  }
}
