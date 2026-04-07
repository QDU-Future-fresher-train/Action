#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: IMU interface module
constructor_args: []
template_args: []
required_hardware:
  - imu
  - scl
  - sda
depends: []
=== END MANIFEST === */
// clang-format on

#include "RMMotor.hpp"
#include "app_framework.hpp"
#include "pid.hpp"
#include "stm32f4xx_hal.h"
#include "thread.hpp"
using namespace LibXR;

#define task_stack_depth 2048
#define TARGET_ANGLE M_PI_4

LibXR::HardwareContainer hw;
LibXR::ApplicationManager app;
LibXR::Thread thread_;

class Action : public LibXR::Application {
 public:
  Action(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
         RMMotor* motor_, LibXR::PID<float>::Param speed_pid_param,
         LibXR::PID<float>::Param position_pid_param)
      : motor(motor_),
        pid_speed(speed_pid_param),
        pid_position(position_pid_param) {
    // Hardware initialization example:
    // auto dev = hw.template Find<LibXR::GPIO>("led");
    thread_.Create(this, ThreadFunc, "ActionThread", task_stack_depth,
                   LibXR::Thread::Priority::MEDIUM);
  }

  static void ThreadFunc(Action* action) {

    // action->motor->Update();
    // action->feedback = action->motor->GetFeedback();
    LibXR::Thread::Sleep(5);
    action->motor->Update();
    action->feedback = action->motor->GetFeedback();
    float target_angle = TARGET_ANGLE + action->feedback.abs_angle;

    while (true) {
      action->motor->Update();
      action->feedback = action->motor->GetFeedback();
      float pid_out =action->pid_position.Calculate(target_angle, action->feedback.abs_angle, 0.01);
      action->motor->CurrentControl(pid_out);
      LibXR::Thread::Sleep(10);
    }
  }

  void OnMonitor() override {}

 private:
  RMMotor* motor;
  Motor::Feedback feedback;

  LibXR::PID<float> pid_position;
  LibXR::PID<float> pid_speed;//没用到
};
