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
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <algorithm>


#define PI 3.14159265358979323846
class Action : public LibXR::Application {
public:
  /**
   *@brief 构造函数初始化数据成员
   *
   *@param hw 硬件容器
   *@param app 应用管理器
   *@param motor_yaw 电机实例化
   *@param task_stack_depth 任务栈深度
   */
  Action(LibXR::HardwareContainer &hw, LibXR::ApplicationManager &app,
         Motor* motor_yaw, uint32_t task_stack_depth) 
      : motor_yaw_(motor_yaw){

    UNUSED(hw);
    UNUSED(app);

    thread_.Create(this, ThreadFunc, "ActionThread", task_stack_depth,
                   LibXR::Thread::Priority::MEDIUM);

  }

  /**
   * @brief 线程函数
   *
   * @param action action实例指针
   */
  static void ThreadFunc(Action *action) {
    action->cmd.mode = ControlMode::MODE_CURRENT;

    float target_yaw_angle = PI * 0.25f;//目标角度


    extern pid_struct_t action_yaw_angle_pid;   // 角度环
    extern pid_struct_t action_yaw_speed_pid;   // 速度环（输出电流）

    // 速度环
    action->pid_init(&action_yaw_speed_pid, 25.0f, 0, 0, 5000.0f, 16384.0f); 
    // 角度环
    action->pid_init(&action_yaw_angle_pid, 400.0f, 0, 0, 0, 400.0f);      

    while (true) {

      action->Update();

    const Feedback& feedback = action->motor_yaw_->GetFeedback();

      target_yaw_angle = PI * 0.25f; //目标角度

      // 1. 获取当前电机角度
      float now_yaw_angle = feedback.abs_angle;

       // 2. 角度环 → 期望速度
        action->pid_calc(&action_yaw_angle_pid, target_yaw_angle, now_yaw_angle);

        // 3. 速度环 → 期望电流
        action->cmd.velocity = action->pid_calc(&action_yaw_speed_pid, 
                 action_yaw_angle_pid.output,      // 期望速度
                 feedback.velocity); // 实际速度

        // 4. 发送电流控制命令
        action->motor_yaw_->Control(action->cmd); 


        LibXR::Thread::Sleep(10);
    }
  }

   /**
   * @brief 更新电机反馈及状态
   */
  void Update() {
    motor_yaw_->Update();
  }
  LibXR::Thread thread_;
  void OnMonitor() override {}

private:

  //电机实例化
  Motor* motor_yaw_;

  //统一命令结构体
  MotorCmd cmd;

  //积分系数
  typedef struct{
  float kp;      // 比例
    float ki;      // 积分
    float kd;      // 微分
    float i_max;   // 积分限幅
    float out_max; // 输出限幅
    float ref;     // 目标值
    float fdb;     // 反馈值
    float err[2];  // 误差历史
    float p_out;
    float i_out;
    float d_out;
    float output;
} pid_struct_t;



//闭环控制初始化
void pid_init(pid_struct_t *pid, float kp, float ki, float kd, float i_max, float out_max)
{
  pid->kp      = kp;
  pid->ki      = ki;
  pid->kd      = kd;
  pid->i_max   = i_max;
  pid->out_max = out_max;
    
  // 建议把历史误差也清零（防止上电乱跳）
  pid->err[0] = pid->err[1] = 0;
  pid->i_out = 0;
}
//限幅函数
void LIMIT_MIN_MAX(float *value, float min, float max)
{
    if (*value < min) *value = min;
    else if (*value > max) *value = max;
}

//pid闭环控制
float pid_calc(pid_struct_t *pid, float ref, float fdb)
{
    pid->ref = ref;
    pid->fdb = fdb;
    
    // 更新误差（保存上一次误差用于微分）
    pid->err[1] = pid->err[0];
    pid->err[0] = pid->ref - pid->fdb;
    
    // P + I + D
    pid->p_out  = pid->kp * pid->err[0];
    pid->i_out += pid->ki * pid->err[0];           // 积分累加
    pid->d_out  = pid->kd * (pid->err[0] - pid->err[1]);
    
    LIMIT_MIN_MAX(&pid->i_out, -pid->i_max, pid->i_max);   // 积分限幅
    
    pid->output = pid->p_out + pid->i_out + pid->d_out;
    LIMIT_MIN_MAX(&pid->output, -pid->out_max, pid->out_max); // 输出限幅
    
    return pid->output;
}

};
