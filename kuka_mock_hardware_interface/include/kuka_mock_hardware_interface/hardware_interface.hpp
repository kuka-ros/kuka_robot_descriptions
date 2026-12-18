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

#ifndef KUKA_MOCK_HARDWARE_INTERFACE__HARDWARE_INTERFACE_HPP_
#define KUKA_MOCK_HARDWARE_INTERFACE__HARDWARE_INTERFACE_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "kuka_drivers_core/interpolation_count_tracker.hpp"
#include "mock_components/generic_system.hpp"

using hardware_interface::return_type;

namespace kuka_mock_hardware_interface
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class KukaMockHardwareInterface : public mock_components::GenericSystem
{
public:
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;

  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_command_interface_descriptions() override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  kuka_drivers_core::InterpolationCountTracker interpolation_count_tracker_;

  // KUKA-specific parameters
  std::chrono::nanoseconds cycle_time_nano_;
  int roundtrip_time_micro_;
  std::string interface_prefix_;
  std::string driver_version_;
  bool is_async_hardware_ = false;
  bool init_clock_ = true;
  std::chrono::steady_clock::time_point next_iteration_time_;
};

}  // namespace kuka_mock_hardware_interface

#endif  // KUKA_MOCK_HARDWARE_INTERFACE__HARDWARE_INTERFACE_HPP_
