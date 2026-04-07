#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 电机转动45度
constructor_args: []
template_args: []
required_hardware: []
depends:
  - Motor
=== END MANIFEST === */
// clang-format on

#include "Motor.hpp"
#include "app_framework.hpp"
#include "cycle_value.hpp"
#include "pid.hpp"
#include "thread.hpp"

#define PI 3.14159265358979323846

class Action : public LibXR::Application {
 public:
  /**
   *@brief 构造函数初始化数据成员
   *
   *@param hw 硬件容器
   *@param app 应用管理器
   *@param motor_yaw 电机实例化
   */
  Action(LibXR::HardwareContainer &hw, LibXR::ApplicationManager &app,
         Motor *motor_yaw)
      : LibXR::Application(),
        motor_yaw_(motor_yaw),
        pid_angle_(CreateAnglePIDParam()),
        pid_speed_(CreateSpeedPIDParam()) {
    UNUSED(hw);
    UNUSED(app);

    thread_.Create(this, ThreadFunc, "ActionThread", 1024,
                   LibXR::Thread::Priority::MEDIUM);
  }

  /**
   * @brief 线程函数
   *
   * @param action action实例指针
   */
  static void ThreadFunc(Action *action) {
    action->cmd.mode = ControlMode::MODE_CURRENT;
    const float target_yaw_angle = PI * 0.25f;  // 目标角度 45°

    while (true) {
      action->Update();
      const Feedback &feedback = action->motor_yaw_->GetFeedback();

      // 1. 角度环PID计算，输出目标速度
      float target_speed =
          action->pid_angle_.Calculate(target_yaw_angle, feedback.abs_angle,
                                       0.01f  // 控制周期10ms
          );

      // 2. 速度环PID计算，输出目标电流
      float target_current =
          action->pid_speed_.Calculate(target_speed, feedback.velocity, 0.01f);

      // 3. 发送电流控制命令
      action->cmd.velocity = target_current;
      action->motor_yaw_->Control(action->cmd);

      LibXR::Thread::Sleep(10);
    }
  }

  /**
   * @brief 更新电机反馈及状态
   */
  void Update() { motor_yaw_->Update(); }

  /**
   * @brief 必须实现的纯虚函数，用于应用监控（空实现即可）
   */
  void OnMonitor() override {

  }

 private:
  // 角度环PID参数配置
  LibXR::PID<float>::Param CreateAnglePIDParam() {
    LibXR::PID<float>::Param p;
    p.k = 1.0f;
    p.p = 400.0f;
    p.i = 0.0f;
    p.d = 0.0f;
    p.i_limit = 0.0f;
    p.out_limit = 400.0f;
    p.cycle = true;  // 角度控制必须开启周期处理，解决0~360°环绕问题
    return p;
  }

  // 速度环PID参数配置
  LibXR::PID<float>::Param CreateSpeedPIDParam() {
    LibXR::PID<float>::Param p;
    p.k = 1.5f;
    p.p = 25.0f;
    p.i = 0.0f;
    p.d = 0.0f;
    p.i_limit = 5000.0f;
    p.out_limit = 16384.0f;
    p.cycle = false;  // 速度不是周期量，关闭
    return p;
  }

  // 电机实例
  Motor *motor_yaw_;

  // 电机控制命令
  MotorCmd cmd;

  // 控制线程
  LibXR::Thread thread_;

  // 串级PID控制器（使用pid.hpp）
  LibXR::PID<float> pid_angle_;  // 角度环
  LibXR::PID<float> pid_speed_;  // 速度环
};
