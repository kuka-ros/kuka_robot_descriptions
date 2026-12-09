// Copyright 2026 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "kuka_mock_hardware_interface/hardware_interface.hpp"
#include "kuka_mock_hardware_interface/hardware_interface_types.hpp"

#include <limits>
#include <thread>

#include "rcutils/logging_macros.h"

namespace kuka_mock_hardware_interface
{
namespace
{
hardware_interface::InterfaceDescription make_interface(
  const std::string & prefix, const char * name, const char * initial_value = "0")
{
  hardware_interface::InterfaceInfo info{};
  info.name = name;
  info.initial_value = initial_value;
  return {prefix, info};
}
}  // namespace

CallbackReturn KukaMockHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  auto ret = mock_components::GenericSystem::on_init(params);
  if (ret != CallbackReturn::SUCCESS)
  {
    return ret;
  }

  // Parse KUKA-specific parameters
  auto info = get_hardware_info();
  is_async_hardware_ = info.is_async;
  auto it = info.hardware_parameters.find("cycle_time_ms");
  if (it != info.hardware_parameters.end() && std::stoi(it->second) > 0)
  {
    cycle_time_nano_ = std::chrono::nanoseconds(std::stoi(it->second) * 1'000'000);
    RCUTILS_LOG_INFO_NAMED(
      "mock_generic_system", "Using configured cycle time of %d [ms]", std::stoi(it->second));
  }
  else
  {
    cycle_time_nano_ = std::chrono::nanoseconds(4'000'000);  // Default to 4 ms
    RCUTILS_LOG_INFO_NAMED("mock_generic_system", "Using default cycle time of 4 [ms]");
  }

  it = info.hardware_parameters.find("roundtrip_time_micro");
  if (it != info.hardware_parameters.end() && std::stoi(it->second) > 0)
  {
    roundtrip_time_micro_ = std::stoi(it->second);
    RCUTILS_LOG_INFO_NAMED(
      "mock_generic_system", "Setting allowed roundtrip time to %d [us]", std::stoi(it->second));
  }
  else
  {
    roundtrip_time_micro_ = 0;  // Default to no timeout checking
    RCUTILS_LOG_INFO_NAMED("mock_generic_system", "Roundtrip time will not be monitored");
  }

  interface_prefix_ = info.name + "/";
  it = info.hardware_parameters.find("interface_prefix");
  if (it != info.hardware_parameters.end())
  {
    interface_prefix_ = it->second;
  }

  it = info.hardware_parameters.find("driver_version");
  if (it != info.hardware_parameters.end())
  {
    driver_version_ = it->second;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaMockHardwareInterface::on_configure(const rclcpp_lifecycle::State & state)
{
  auto ret = mock_components::GenericSystem::on_configure(state);
  if (ret != CallbackReturn::SUCCESS)
  {
    return ret;
  }
  init_clock_ = true;
  interpolation_count_initialized_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaMockHardwareInterface::on_activate(const rclcpp_lifecycle::State & state)
{
  auto ret = mock_components::GenericSystem::on_activate(state);
  if (ret != CallbackReturn::SUCCESS)
  {
    return ret;
  }
  set_state(
    interface_prefix_ + hardware_interface::STATE_PREFIX + "/" + hardware_interface::SERVER_STATE,
    static_cast<double>(HardwareEvent::CONTROL_STARTED));
  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaMockHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & state)
{
  auto ret = mock_components::GenericSystem::on_deactivate(state);
  if (ret != CallbackReturn::SUCCESS)
  {
    return ret;
  }
  set_state(
    interface_prefix_ + hardware_interface::STATE_PREFIX + "/" + hardware_interface::SERVER_STATE,
    static_cast<double>(HardwareEvent::CONTROL_STOPPED));
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::InterfaceDescription>
KukaMockHardwareInterface::export_unlisted_state_interface_descriptions()
{
  auto state_interfaces =
    mock_components::GenericSystem::export_unlisted_state_interface_descriptions();

  const auto fri_state_prefix = interface_prefix_ + hardware_interface::FRI_STATE_PREFIX;
  const auto state_prefix = interface_prefix_ + hardware_interface::STATE_PREFIX;

  state_interfaces.emplace_back(
    make_interface(fri_state_prefix, hardware_interface::SESSION_STATE));
  state_interfaces.emplace_back(
    make_interface(fri_state_prefix, hardware_interface::CONNECTION_QUALITY));
  state_interfaces.emplace_back(make_interface(fri_state_prefix, hardware_interface::SAFETY_STATE));
  state_interfaces.emplace_back(make_interface(fri_state_prefix, hardware_interface::COMMAND_MODE));
  state_interfaces.emplace_back(make_interface(fri_state_prefix, hardware_interface::CONTROL_MODE));
  state_interfaces.emplace_back(
    make_interface(fri_state_prefix, hardware_interface::OPERATION_MODE));
  state_interfaces.emplace_back(make_interface(fri_state_prefix, hardware_interface::DRIVE_STATE));
  state_interfaces.emplace_back(make_interface(fri_state_prefix, hardware_interface::OVERLAY_TYPE));
  state_interfaces.emplace_back(
    make_interface(fri_state_prefix, hardware_interface::TRACKING_PERFORMANCE, "1"));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::SERVER_STATE));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::CONTROL_MODE));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::CYCLE_TIME));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::DRIVES_POWERED));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::EMERGENCY_STOP));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::GUARD_STOP));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::IN_MOTION));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::MOTION_POSSIBLE));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::OPERATION_MODE));
  state_interfaces.emplace_back(
    make_interface(state_prefix, hardware_interface::ROBOT_STOPPED, "1"));
  state_interfaces.emplace_back(make_interface(state_prefix, hardware_interface::BRAKE_TEST_DUE));
  state_interfaces.emplace_back(
    make_interface(state_prefix, hardware_interface::BRAKE_TEST_WARNING));
  if (driver_version_ == "mxa_rsi")
  {
    state_interfaces.emplace_back(
      make_interface(state_prefix, hardware_interface::BRAKE_TEST_STATE));
    state_interfaces.emplace_back(
      make_interface(state_prefix, hardware_interface::BRAKE_TEST_ERROR_CODE));
  }

  return state_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
KukaMockHardwareInterface::export_unlisted_command_interface_descriptions()
{
  auto command_interfaces =
    mock_components::GenericSystem::export_unlisted_command_interface_descriptions();

  const auto config_prefix = interface_prefix_ + hardware_interface::CONFIG_PREFIX;

  command_interfaces.emplace_back(make_interface(config_prefix, hardware_interface::CONTROL_MODE));
  command_interfaces.emplace_back(
    make_interface(config_prefix, hardware_interface::INTERPOLATION_COUNT));
  command_interfaces.emplace_back(
    make_interface(config_prefix, hardware_interface::RECEIVE_MULTIPLIER, "1"));
  command_interfaces.emplace_back(
    make_interface(config_prefix, hardware_interface::SEND_PERIOD, "10"));
  command_interfaces.emplace_back(make_interface(config_prefix, hardware_interface::DRIVE_STATE));
  command_interfaces.emplace_back(
    make_interface(config_prefix, hardware_interface::INTERPOLATION_START_COUNT, "0"));
  command_interfaces.emplace_back(
    make_interface(config_prefix, hardware_interface::CYCLE_TIME, "4"));
  if (driver_version_ == "mxa_rsi")
  {
    command_interfaces.emplace_back(make_interface(
      interface_prefix_ + hardware_interface::COMMAND_PREFIX,
      hardware_interface::BRAKE_TEST_REQUEST));
  }

  return command_interfaces;
}

return_type KukaMockHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto ret = mock_components::GenericSystem::read(time, period);
  if (ret != return_type::OK)
  {
    return ret;
  }

  if (init_clock_)
  {
    // Initialize from a monotonic clock to avoid wall-clock jumps
    next_iteration_time_ = std::chrono::steady_clock::now();
    init_clock_ = false;
    // Async hw interface should not block in the first cycle
    if (get_hardware_info().is_async)
    {
      next_iteration_time_ -= std::chrono::nanoseconds(cycle_time_nano_);
    }
  }

  next_iteration_time_ += std::chrono::nanoseconds(cycle_time_nano_);
  std::this_thread::sleep_until(next_iteration_time_);

  return return_type::OK;
}

return_type KukaMockHardwareInterface::write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto ret = mock_components::GenericSystem::write(time, period);
  if (ret != return_type::OK)
  {
    return ret;
  }

  if (roundtrip_time_micro_ != 0)
  {
    const auto now = std::chrono::steady_clock::now();
    const auto allowed_time =
      next_iteration_time_ + std::chrono::microseconds(roundtrip_time_micro_);

    if (now > allowed_time)
    {
      RCUTILS_LOG_WARN_NAMED("mock_generic_system", "Cycle exceeded allowed round-trip time");
    }
  }

  const auto interpolation_count_name = interface_prefix_ + hardware_interface::CONFIG_PREFIX +
                                        "/" + hardware_interface::INTERPOLATION_COUNT;
  uint32_t current_count = static_cast<uint32_t>(get_command(interpolation_count_name));
  // Skip validation while count is 0: EventBroadcaster only increments after all HW interfaces
  // report CONTROL_STARTED
  if (current_count > 0 && interpolation_count_initialized_)
  {
    const uint32_t expected_count =
      (last_interpolation_count_command_ == std::numeric_limits<uint32_t>::max())
        ? 0
        : last_interpolation_count_command_ + 1;

    if (current_count != expected_count)
    {
      if (is_async_hardware_)
      {
        const auto retry_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1);
        const auto retry_step = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::microseconds(200));

        // Async components may lag one cycle behind controller updates; retry up to 1 ms if only
        // one cycle behind
        while (current_count == expected_count - 1)
        {
          const auto now = std::chrono::steady_clock::now();
          if (now >= retry_deadline)
          {
            break;
          }

          auto sleep_time = retry_step;
          const auto remaining = retry_deadline - now;
          if (remaining < sleep_time)
          {
            sleep_time = remaining;
          }

          std::this_thread::sleep_for(sleep_time);
          current_count = static_cast<uint32_t>(get_command(interpolation_count_name));
        }
      }

      if (current_count != expected_count)
      {
        RCUTILS_LOG_WARN_NAMED(
          "mock_generic_system", "interpolation_count mismatch before write: expected %u, got %u",
          expected_count, current_count);
      }
    }
  }
  if (current_count > 0)
  {
    interpolation_count_initialized_ = true;
    last_interpolation_count_command_ = current_count;
  }

  return return_type::OK;
}

}  // namespace kuka_mock_hardware_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  kuka_mock_hardware_interface::KukaMockHardwareInterface, hardware_interface::SystemInterface)
