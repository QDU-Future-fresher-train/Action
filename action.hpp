#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: GM6020 Motor Action Loop
constructor_args: []
template_args: []
required_hardware:
  - can
depends: []
=== END MANIFEST === */
// clang-format on

#include "app_framework.hpp"
#include "libxr_def.hpp"
#include "motor.hpp"

class action : public LibXR::Application {
public:
 action(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
        motor* motor_1)
     : motor_2_(motor_1) {
   motor_2_->current_pos_ = 0.0f;  // 从 0° 开始
  //  motor_2_->Initialize();
   thread_.Create(this, ThreadFunc, "actionThread", 2048,
                  LibXR::Thread::Priority::MEDIUM);
   // ThreadFunc(this); // not needed: thread is already running
 }
 LibXR::Thread thread_;
  void OnMonitor() override {}

private:
  static constexpr uint32_t TASK_STACK_DEPTH = 512;

  motor* motor_2_;

      static void
      ThreadFunc(action* self) {
    LibXR::Thread::Sleep(2);
    self->motor_2_->Update();
    self->motor_2_->SetTargetPosition((self->motor_2_->current_pos_ + M_PI/4.0f));  // 每次增加 45°
      LibXR::Thread::Sleep(2);  // 1s 周期

      //self->motor_2_->Update();
      while (true) {

        self->motor_2_->Update();
        LibXR::Thread::Sleep(1);  // 1ms 周期
    }
  }
};
