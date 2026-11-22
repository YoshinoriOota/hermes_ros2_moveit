#ifndef ARM_PICO_HARDWARE__PICO_SYSTEM_HPP_
#define ARM_PICO_HARDWARE__PICO_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace arm_pico_hardware
{

class PicoSystem : public hardware_interface::SystemInterface
{
public:
  // PicoSystem の初期化、起動、停止　処理
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State & prev) override;
  hardware_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State & prev) override;

  // Command / State インターフェス
  std::vector<hardware_interface::StateInterface> 
                export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> 
                export_command_interfaces() override;

  // read() / write() 50Hzサイクルでまわす処理
  hardware_interface::return_type read(
      const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
      const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t kNumCh = 6;

  // インターフェースの実体(コントローラと共有する変数)
  std::vector<double> positions_;   // 状態:read() がここへ書く
  std::vector<double> commands_;    // 指令:write() がここから読む

  // Pico からの最新報告（サブスクライブ・スレッドと共有するので atomic）
  std::array<std::atomic<float>, kNumCh> latest_state_;
  std::atomic<bool> state_received_{false};

  size_t ch_of_[kNumCh];             // 駆動対象の番号 → チャンネルの対応表
  std::string joint_names_[kNumCh];  // 駆動対象の番号 → URDF上の関節名

  // gripper_mirror_joint は mimic 関節（gripper_joint の動きを反転して連動）。
  // 指令値は受け取らず、URDF の <mimic multiplier="-1"> の通りに角度を計算する。
  // resource_manager は「URDF の宣言とプログラムの公開内容が完全一致」することを
  // 要求するので、state_interface のみを追加でエクスポートしている。
  static constexpr const char * kMirrorJointName = "gripper_mirror_joint";
  static constexpr const char * kMirrorSourceJointName = "gripper_joint";
  size_t gripper_ch_index_ = 0; // positions_/joint_names_ 内の gripper_joint 番号
  double mirror_position_ = 0.0;

  // トピックとのインターフェース
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr state_sub_;
  rclcpp::executors::SingleThreadedExecutor spin_exec_;
  std::thread spin_thread_;
  std_msgs::msg::Float32MultiArray cmd_msg_;
};

}  // namespace arm_pico_hardware
#endif
