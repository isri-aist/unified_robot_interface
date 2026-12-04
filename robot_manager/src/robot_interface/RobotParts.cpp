#include <robot_interface/RobotParts.h>

#include <fmt/core.h>

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <unordered_map>

namespace robot_manager
{

namespace
{

/// A deep copy of `config`: mc_rtc::Configuration copies share their data.
mc_rtc::Configuration copyOf(const mc_rtc::Configuration & config)
{
  mc_rtc::Configuration copy;
  copy.load(config);
  return copy;
}

/// "robot 'r'" or "part 'p' of robot 'r'", for error messages.
std::string where(const std::string & robot, const std::string & part)
{
  if(part.empty() || part == robot) return fmt::format("robot '{}'", robot);
  return fmt::format("part '{}' of robot '{}'", part, robot);
}

/// Fill a part's defaults and check its required keys, as flat entries always
/// were.
void processPartSettings(mc_rtc::Configuration & config,
                         double timestep,
                         const std::string & robot,
                         const std::string & part)
{
  if(!config.has("module"))
  {
    throw std::runtime_error(fmt::format("Missing 'module' configuration for {}\n", where(robot, part)));
  }

  if(!config.has("controller")) config.add("controller");
  if(!config("controller").has("mode")) config("controller").add("mode", std::string{"position"});
  // Defaults to the mc_rtc Timestep.
  if(!config("controller").has("time_step")) config("controller").add("time_step", timestep);

  // robot_interface carries the driver name and the robot-side ip/port.
  if(!config.has("robot_interface"))
  {
    throw std::runtime_error(fmt::format("Missing 'robot_interface' configuration for {}\n", where(robot, part)));
  }
  for(const auto * key : {"driver", "ip", "port"})
  {
    if(!config("robot_interface").has(key))
    {
      throw std::runtime_error(
          fmt::format("Missing 'robot_interface.{}' configuration for {}\n", key, where(robot, part)));
    }
  }

  if(!config.has("network_interface")) config.add("network_interface");
  if(!config("network_interface").has("protocol"))
  {
    config("network_interface").add("protocol", std::string{"zenoh/shm"});
  }
}

} // namespace

std::string PartConfig::module() const
{
  return config("module");
}

std::string PartConfig::prefix() const
{
  return config("prefix");
}

std::vector<RobotConfig> readRobots(const mc_rtc::Configuration & robots, double timestep)
{
  std::vector<RobotConfig> result;
  /// Part name -> the robot it was first seen in: part names are unique
  /// across the fleet (they are interface names and Zenoh keys).
  std::unordered_map<std::string, std::string> part_robot;
  for(const auto & robot_name : robots.keys())
  {
    const mc_rtc::Configuration entry = robots(robot_name);
    RobotConfig robot;
    robot.name = robot_name;

    if(entry.has("parts"))
    {
      if(entry.has("base"))
      {
        throw std::runtime_error(fmt::format(
            "'base' is not allowed on robot '{}', which has 'parts': give each part its settings\n", robot_name));
      }
      if(!entry.has("module"))
      {
        throw std::runtime_error(fmt::format("Missing 'module' configuration for robot '{}'\n", robot_name));
      }
      robot.module = static_cast<std::string>(entry("module"));
      const mc_rtc::Configuration parts = entry("parts");
      for(const auto & part_name : parts.keys())
      {
        if(parts(part_name).has("base"))
        {
          throw std::runtime_error(fmt::format("'base' is not allowed inside {}: it only applies to flat entries\n",
                                               where(robot_name, part_name)));
        }
        PartConfig part;
        part.name = part_name;
        part.config = copyOf(parts(part_name));
        processPartSettings(part.config, timestep, robot_name, part_name);
        part.config.add("prefix", part.config("prefix", part_name + "_"));
        robot.parts.push_back(std::move(part));
      }
    }
    else
    {
      // A flat entry: one part named after the robot, the entry its settings.
      mc_rtc::Configuration config;
      if(entry.has("base"))
      {
        // Copy the settings of a previous robot, then override them.
        config.load(robots(entry("base")));
      }
      config.load(entry);
      processPartSettings(config, timestep, robot_name, robot_name);
      // A flat entry's part has no prefix, whatever the entry or its base say.
      config.add("prefix", std::string{});

      PartConfig part;
      part.name = robot_name;
      part.config = config;
      robot.module = part.module();
      robot.parts.push_back(std::move(part));
    }

    for(const auto & part : robot.parts)
    {
      const auto [it, inserted] = part_robot.emplace(part.name, robot_name);
      if(!inserted)
      {
        throw std::runtime_error(fmt::format("{} has the same name as {}: part names must be unique across the "
                                             "fleet (a flat robot's part is named after the robot)\n",
                                             where(robot_name, part.name), where(it->second, part.name)));
      }
    }

    result.push_back(std::move(robot));
  }
  return result;
}

RobotParts::RobotParts(const RobotConfig & config, const robot_controller::Controller & controller) : name_(config.name)
{
  std::vector<std::string> robot_joints;
  try
  {
    robot_joints = controller.jointNames(robot_controller::JointNamesOf::ROBOT, config.name);
  }
  catch(const std::exception & e)
  {
    throw std::runtime_error(
        fmt::format("[RobotManager] Robot '{}' is not a robot of the controller: {}", config.name, e.what()));
  }

  std::unordered_map<std::string, size_t> robot_index;
  for(size_t i = 0; i < robot_joints.size(); ++i) robot_index[robot_joints[i]] = i;
  /// owner[i]: the index in config.parts of the part owning the robot's joint i.
  std::vector<std::optional<size_t>> owner(robot_joints.size());

  for(const auto & part_config : config.parts)
  {
    std::vector<std::string> module_joints;
    try
    {
      module_joints = controller.jointNames(robot_controller::JointNamesOf::MODULE, part_config.module());
    }
    catch(const std::exception & e)
    {
      throw std::runtime_error(fmt::format("[RobotManager] Cannot read the joints of module '{}' of {}: {}",
                                           part_config.module(), where(config.name, part_config.name), e.what()));
    }

    Part part;
    part.name = part_config.name;
    part.prefix = part_config.prefix();
    part.robot_indices.reserve(module_joints.size());
    for(const auto & joint : module_joints)
    {
      const auto it = robot_index.find(part.prefix + joint);
      if(it == robot_index.end())
      {
        throw std::runtime_error(fmt::format("[RobotManager] Joint '{}' of module '{}' of {} is not a joint of the "
                                             "robot (looked for '{}')",
                                             joint, part_config.module(), where(config.name, part_config.name),
                                             part.prefix + joint));
      }
      auto & joint_owner = owner[it->second];
      if(joint_owner)
      {
        throw std::runtime_error(fmt::format("[RobotManager] Joint '{}' of robot '{}' belongs to both part '{}' and "
                                             "part '{}': give the parts prefixes that tell their joints apart",
                                             it->first, config.name, config.parts[*joint_owner].name,
                                             part_config.name));
      }
      joint_owner = parts_.size();
      part.robot_indices.push_back(it->second);
    }
    parts_.push_back(std::move(part));
  }

  for(size_t i = 0; i < robot_joints.size(); ++i)
  {
    if(!owner[i])
    {
      throw std::runtime_error(fmt::format("[RobotManager] Joint '{}' of robot '{}' belongs to none of its parts "
                                           "(no part's module has it once prefixed)",
                                           robot_joints[i], config.name));
    }
  }

  q_.assign(robot_joints.size(), 0.0);
}

const std::string & RobotParts::name() const
{
  return name_;
}

std::vector<std::string> RobotParts::partNames() const
{
  std::vector<std::string> names;
  names.reserve(parts_.size());
  for(const auto & part : parts_) names.push_back(part.name);
  return names;
}

namespace
{
template<typename Parts>
auto & findPart(Parts & parts, const std::string & robot, const std::string & name)
{
  const auto it = std::find_if(parts.begin(), parts.end(), [&](const auto & p) { return p.name == name; });
  if(it == parts.end()) throw std::out_of_range(fmt::format("Robot '{}' has no part '{}'", robot, name));
  return *it;
}
} // namespace

const std::string & RobotParts::prefix(const std::string & part) const
{
  return findPart(parts_, name_, part).prefix;
}

void RobotParts::setState(const std::string & part_name, const robot_comm::State & state)
{
  auto & part = findPart(parts_, name_, part_name);
  const size_t n = part.robot_indices.size();
  const auto check = [&](const std::vector<double> & values, const char * what)
  {
    if(!values.empty() && values.size() != n)
    {
      throw std::runtime_error(fmt::format("Part '{}' of robot '{}' sent {} joint {} for the {} joints of its module",
                                           part.name, name_, values.size(), what, n));
    }
  };
  check(state.position, "positions");
  check(state.velocity, "velocities");
  check(state.torque, "torques");

  part.state = state;
  for(auto & sensor : part.state.bodySensors) sensor.name = part.prefix + sensor.name;
  for(auto & sensor : part.state.forceSensors) sensor.name = part.prefix + sensor.name;

  if(!state.position.empty())
  {
    for(size_t i = 0; i < n; ++i) q_[part.robot_indices[i]] = state.position[i];
    part.has_state = true;
  }
}

bool RobotParts::hasEveryPart() const
{
  return std::all_of(parts_.begin(), parts_.end(), [](const Part & p) { return p.has_state; });
}

bool RobotParts::isInitialized() const
{
  return initialized_;
}

void RobotParts::updateSensors(robot_controller::Controller & gc)
{
  if(!initialized_ && !hasEveryPart()) return;

  gc.setEncoderValues(name_, q_);

  // Velocities and torques only when every part reports them: otherwise the
  // controller falls back to its own estimate rather than half-invented values.
  const auto merged = [this](std::vector<double> robot_comm::State::* field) -> std::optional<std::vector<double>>
  {
    std::vector<double> values(q_.size(), 0.0);
    for(const auto & part : parts_)
    {
      const auto & part_values = part.state.*field;
      if(part_values.empty()) return std::nullopt;
      for(size_t i = 0; i < part.robot_indices.size(); ++i) values[part.robot_indices[i]] = part_values[i];
    }
    return values;
  };
  if(auto qd = merged(&robot_comm::State::velocity)) gc.setEncoderVelocities(name_, *qd);
  if(auto tau = merged(&robot_comm::State::torque)) gc.setJointTorques(name_, *tau);

  for(const auto & part : parts_)
  {
    for(const auto & bs : part.state.bodySensors)
    {
      gc.setBodySensor(name_, bs.name, bs.orientation, bs.angularVelocity, bs.linearAcceleration);
    }
    for(const auto & fs : part.state.forceSensors) gc.setForceSensor(name_, fs.name, fs.force, fs.torque);
  }

  if(!initialized_)
  {
    gc.initializeRobot(name_, q_);
    initialized_ = true;
    fmt::print("[RobotManager] Robot '{}' initialized from every part's state\n", name_);
  }
}

std::vector<double> RobotParts::command(const std::string & part_name,
                                        robot_controller::ControlMode mode,
                                        const robot_controller::Controller & gc) const
{
  const auto & part = findPart(parts_, name_, part_name);
  const auto robot_command = gc.command(name_, mode);
  if(robot_command.empty()) return {};
  if(robot_command.size() != q_.size())
  {
    throw std::runtime_error(fmt::format("The controller's command for robot '{}' has {} values for its {} joints",
                                         name_, robot_command.size(), q_.size()));
  }
  std::vector<double> values;
  values.reserve(part.robot_indices.size());
  for(const auto index : part.robot_indices) values.push_back(robot_command[index]);
  return values;
}

} // namespace robot_manager
