// Copyright 2022 ROBOTIS CO., LTD.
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
//
// Author: Darby Lim

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp"

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
auto logger = rclcpp::get_logger("turtlebot3_manipulation");
hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  id_ = stoi(info_.hardware_parameters["opencr_id"]);
  usb_port_ = info_.hardware_parameters["opencr_usb_port"];
  baud_rate_ = stoi(info_.hardware_parameters["opencr_baud_rate"]);
  heartbeat_ = 0;

  joints_acceleration_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);

  joints_velocity_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);

  gripper_acceleration_ = stoi(info_.hardware_parameters["dxl_gripper_profile_acceleration"]);
  gripper_velocity_ = stoi(info_.hardware_parameters["dxl_gripper_profile_velocity"]);

  opencr_ = std::make_unique<OpenCR>(id_);
  if (opencr_->open_port(usb_port_)) {
    RCLCPP_INFO(logger, "Succeeded to open port");
  } else {
    RCLCPP_FATAL(logger, "Failed to open port");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->set_baud_rate(baud_rate_)) {
    RCLCPP_INFO(logger, "Succeeded to set baudrate");
  } else {
    RCLCPP_FATAL(logger, "Failed to set baudrate");
    return hardware_interface::CallbackReturn::ERROR;
  }

  int32_t model_number = opencr_->ping();
  RCLCPP_INFO(logger, "OpenCR Model Number %d", model_number);

  if (opencr_->is_connect_manipulator()) {
    RCLCPP_INFO(logger, "Connected manipulator");
  } else {
    RCLCPP_FATAL(logger, "Not connected manipulator");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->is_connect_wheels()) {
    RCLCPP_INFO(logger, "Connected wheels");
  } else {
    RCLCPP_FATAL(logger, "Not connected wheels");
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_wheel_commands_.resize(2, 0.0);

  dxl_joint_commands_.resize(4, 0.0);
  dxl_joint_commands_[0] = 0.0;
  dxl_joint_commands_[1] = -1.05;
  dxl_joint_commands_[2] = 1.05;
  dxl_joint_commands_[3] = 0.0;

  dxl_gripper_commands_.resize(2, 0.0);

  dxl_positions_.resize(info_.joints.size(), 0.0);
  dxl_velocities_.resize(info_.joints.size(), 0.0);

  opencr_sensor_states_.resize(
    info_.sensors[0].state_interfaces.size() +
    info_.sensors[1].state_interfaces.size(),
    0.0);

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
TurtleBot3ManipulationSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint8_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &dxl_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &dxl_velocities_[i]));
  }

  for (uint8_t i = 0, k = 0; i < info_.sensors.size(); i++) {
    for (uint8_t j = 0; j < info_.sensors[i].state_interfaces.size(); j++) {
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(
          info_.sensors[i].name,
          info_.sensors[i].state_interfaces[j].name,
          &opencr_sensor_states_[k++])
      );
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
TurtleBot3ManipulationSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[1]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[2].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[3].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[1]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[4].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[2]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[5].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[3]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[6].name, hardware_interface::HW_IF_POSITION, &dxl_gripper_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[7].name, hardware_interface::HW_IF_POSITION, &dxl_gripper_commands_[1]));

  return command_interfaces;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger, "Ready for start");
  opencr_->send_heartbeat(heartbeat_++);

  RCLCPP_INFO(logger, "Wait for IMU re-calibration");
  opencr_->imu_recalibration();
  rclcpp::sleep_for(std::chrono::seconds(3));

  RCLCPP_INFO(logger, "Joints and wheels torque ON");
  opencr_->joints_torque(opencr::ON);
  opencr_->wheels_torque(opencr::ON);

  opencr_->send_heartbeat(heartbeat_++);
  RCLCPP_INFO(logger, "Set profile acceleration and velocity to joints");
  opencr_->set_joint_profile_acceleration(joints_acceleration_);
  opencr_->set_joint_profile_velocity(joints_velocity_);

  RCLCPP_INFO(logger, "Set profile acceleration and velocity to gripper");
  opencr_->set_gripper_profile_acceleration(gripper_acceleration_);
  opencr_->set_gripper_profile_velocity(gripper_velocity_);

  RCLCPP_INFO(logger, "Set goal current value to gripper");
  opencr_->set_gripper_current();

  RCLCPP_INFO(logger, "System starting");
  opencr_->play_sound(opencr::SOUND::ASCENDING);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger, "Ready for stop");
  opencr_->play_sound(opencr::SOUND::DESCENDING);

  RCLCPP_INFO(logger, "System stopped");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to read wheels and manipulator states");

  if (opencr_->read_all() == false) {
    RCLCPP_WARN(logger, "Failed to read all control table");
  }

  dxl_positions_[0] = opencr_->get_wheel_positions()[opencr::wheels::LEFT];
  dxl_velocities_[0] = opencr_->get_wheel_velocities()[opencr::wheels::LEFT];

  dxl_positions_[1] = opencr_->get_wheel_positions()[opencr::wheels::RIGHT];
  dxl_velocities_[1] = opencr_->get_wheel_velocities()[opencr::wheels::RIGHT];

  dxl_positions_[2] = opencr_->get_joint_positions()[opencr::joints::JOINT1];
  dxl_velocities_[2] = opencr_->get_joint_velocities()[opencr::joints::JOINT1];

  dxl_positions_[3] = opencr_->get_joint_positions()[opencr::joints::JOINT2];
  dxl_velocities_[3] = opencr_->get_joint_velocities()[opencr::joints::JOINT2];

  dxl_positions_[4] = opencr_->get_joint_positions()[opencr::joints::JOINT3];
  dxl_velocities_[4] = opencr_->get_joint_velocities()[opencr::joints::JOINT3];

  dxl_positions_[5] = opencr_->get_joint_positions()[opencr::joints::JOINT4];
  dxl_velocities_[5] = opencr_->get_joint_velocities()[opencr::joints::JOINT4];

  dxl_positions_[6] = opencr_->get_gripper_position();
  dxl_velocities_[6] = opencr_->get_gripper_velocity();

  dxl_positions_[7] = opencr_->get_gripper_position();
  dxl_velocities_[7] = opencr_->get_gripper_velocity();

  opencr_sensor_states_[0] = opencr_->get_imu().orientation.x;
  opencr_sensor_states_[1] = opencr_->get_imu().orientation.y;
  opencr_sensor_states_[2] = opencr_->get_imu().orientation.z;
  opencr_sensor_states_[3] = opencr_->get_imu().orientation.w;

  opencr_sensor_states_[4] = opencr_->get_imu().angular_velocity.x;
  opencr_sensor_states_[5] = opencr_->get_imu().angular_velocity.y;
  opencr_sensor_states_[6] = opencr_->get_imu().angular_velocity.z;

  opencr_sensor_states_[7] = opencr_->get_imu().linear_acceleration.x;
  opencr_sensor_states_[8] = opencr_->get_imu().linear_acceleration.y;
  opencr_sensor_states_[9] = opencr_->get_imu().linear_acceleration.z;

  opencr_sensor_states_[10] = opencr_->get_battery().voltage;
  opencr_sensor_states_[11] = opencr_->get_battery().percentage;
  opencr_sensor_states_[12] = opencr_->get_battery().design_capacity;
  opencr_sensor_states_[13] = opencr_->get_battery().present;

  return hardware_interface::return_type::OK;
}

// =====================================================================
// write()：ros2_control 每一輪都會呼叫一次，負責把「指令」送給 OpenCR。
//
// [tb3m_ws patch v2] 為什麼要改：
//   Pi 跟 OpenCR 每通訊一次（送出 + 等回覆）約 31 ms。
//   原廠版每一輪固定送 6 次（心跳、輪子、關節值、關節旗標、夾爪值、夾爪旗標），
//   再加上 read() 讀 1 次，共 7 次 × 31 ms ≈ 0.22 s → /joint_states 只有約 4.5 Hz。
//
// 改法只有一條規則：「指令沒變就不送」。送出的封包內容跟原廠完全一樣。
//   - 心跳：最多每 0.1 秒送一次
//   - 輪子：速度有變才送；輪子在動時，每 0.2 秒再補送一次
//   - 關節、夾爪：指令有變才送
// 實測結果：/joint_states 4.5 Hz → 20 幾 Hz。
//
// （第 1 版曾把關節＋夾爪＋旗標合成一次 22 bytes 寫入，OpenCR 回覆太慢，
//   遲到的回覆被下一次通訊誤收 → stack smashing 崩潰，所以第 2 版拿掉了。）
// 原廠檔案備份在 turtlebot3_manipulation_system.cpp.orig
// =====================================================================
hardware_interface::return_type TurtleBot3ManipulationSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // 只在第一次呼叫時印一行 log。看到 "patched v2" 就代表載入的是這個改過的版本
  RCLCPP_INFO_ONCE(logger, "Start to write wheels and manipulator commands [tb3m_ws patched v2: write only on change]");

  using namespace std::chrono_literals;                   // 讓程式可以直接寫 100ms、200ms 這種時間
  const auto now = std::chrono::steady_clock::now();      // 現在的時間（用來算「距離上次送過了多久」）
  constexpr double EPS = 1e-5;                            // 門檻：兩個數字差超過 0.00001 才算「有變」
                                                          // （小數在電腦裡會有極小誤差，不能直接用 == 比）

  // ---------- 1. 心跳 ----------
  // OpenCR 要定期收到心跳，才知道 Pi 還活著。原廠每輪都送，這裡改成最多每 0.1 秒送一次。
  if (now - last_hb_time_ >= 100ms) {
    opencr_->send_heartbeat(heartbeat_++);                // 送心跳（每次數字 +1）
    last_hb_time_ = now;                                  // 記下這次送的時間
  }

  // ---------- 2. 輪子 ----------
  // wheel_changed：這輪的輪速指令跟上次送出的是否不同
  //   「!have_last_wheel_cmd_」= 從來沒送過 → 一定要送第一次
  //   「||」是「或」：前後任一個成立，整句就成立
  bool wheel_changed = !have_last_wheel_cmd_ ||
    last_wheel_cmd_.size() != dxl_wheel_commands_.size();
  bool wheel_moving = false;                              // 輪子現在是否在動（速度不是 0）
  for (size_t i = 0; i < dxl_wheel_commands_.size(); i++) {   // 逐一檢查每個輪子（左、右）
    // 跟上次送的速度差超過門檻 → 算有變
    if (!wheel_changed && std::abs(dxl_wheel_commands_[i] - last_wheel_cmd_[i]) > EPS) {
      wheel_changed = true;
    }
    // 速度不是 0 → 輪子在動
    if (std::abs(dxl_wheel_commands_[i]) > EPS) {wheel_moving = true;}
  }
  // 有變就送；或是輪子在動、而且距離上次送已經超過 0.2 秒，也補送一次
  // （補送是保險：萬一 OpenCR 太久沒收到輪子指令，可能會自己停車）
  if (wheel_changed || (wheel_moving && now - last_wheel_time_ >= 200ms)) {
    if (opencr_->set_wheel_velocities(dxl_wheel_commands_) == false) {
      RCLCPP_ERROR(logger, "Can't control wheels");       // 送失敗：不更新紀錄，下一輪會自動再送
    } else {
      last_wheel_cmd_ = dxl_wheel_commands_;              // 送成功：記住這次送了什麼
      have_last_wheel_cmd_ = true;
      last_wheel_time_ = now;                             // 也記住送的時間
    }
  }

  // ---------- 3. 手臂關節（joint1 ~ joint4）----------
  // 4 個關節角度只要有任何一個跟上次不同，就要送
  bool joints_changed = !have_last_arm_cmd_ ||
    last_joint_cmd_.size() != dxl_joint_commands_.size();
  // 「!joints_changed &&」：一旦發現有變就不用再比下去了
  for (size_t i = 0; !joints_changed && i < dxl_joint_commands_.size(); i++) {
    if (std::abs(dxl_joint_commands_[i] - last_joint_cmd_[i]) > EPS) {joints_changed = true;}
  }
  if (joints_changed) {
    // 用原廠的函式送：先送 4 個目標角度，再送「照做」旗標（共 2 次通訊，跟原廠一樣）
    if (opencr_->set_joint_positions(dxl_joint_commands_) == false) {
      RCLCPP_ERROR(logger, "Can't control joints");       // 送失敗：下一輪會自動再送
    } else {
      last_joint_cmd_ = dxl_joint_commands_;              // 送成功：記住這次送的角度
      have_last_arm_cmd_ = true;
    }
  }
  // 手臂不動的時候，上面整段都不會送東西 → 這就是變快的主要原因

  // ---------- 4. 夾爪 ----------
  // 夾爪目標位置有變（或從來沒送過）才送
  if (!have_last_gripper_cmd_ || std::abs(dxl_gripper_commands_[0] - last_gripper_cmd_) > EPS) {
    if (opencr_->set_gripper_position(dxl_gripper_commands_[0]) == false) {
      RCLCPP_ERROR(logger, "Can't control gripper");
    } else {
      last_gripper_cmd_ = dxl_gripper_commands_[0];
      have_last_gripper_cmd_ = true;
    }
  }

  return hardware_interface::return_type::OK;
}
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  robotis::turtlebot3_manipulation_hardware::TurtleBot3ManipulationSystemHardware,
  hardware_interface::SystemInterface)
