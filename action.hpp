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
#include "motor.hpp"

class action : public LibXR::Application {
public:
  action(LibXR::HardwareContainer &hw, LibXR::ApplicationManager &app) {
    motor_(hw, app, {               // ← 这里实例化电机
        .feedback_id   = 0x205,       // 改成你的电机实际反馈 ID
        .can_bus_name  = "can1",      // 你的板子通常是 can1
        .reverse       = false        // 根据实际方向改
      })
{
    // ================ 自动执行 45° 阶跃 ================
    float current_deg = motor_.GetFeedback().position * 180.0f / M_PI;
    motor_.SetTargetPosition(current_deg + 45.0f);   // 一上电就转 45 度
}
    // Hardware initialization example:
    // auto dev = hw.template Find<LibXR::GPIO>("led");
  }

  void OnMonitor() override {}

private:
motor motor_;
};
