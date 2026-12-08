#pragma once   //头文件保护
//等效于#ifndef

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 靶车控制模块：yaw 轴速度环闭环控制,以及传动轴的控制/ Target control Module with velocity loops on the yaw axes
depends:
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "Eigen/Core"
#include "Motor.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "gpio.hpp"
#include "math.h"


/**
 * @brief 按键模式事件。
 *        TargetCar mode events.
 */
enum class TargetCarEvent : uint8_t
{
  Homing_Left,            ///< 上电先低速寻找左端，结束条件堵转
  Homing_Right,         ///<左端堵转后进入该模式，结束条件堵转，该状态的意义为自动标定量程，防止机械状态稍微变化，引起的出现参数不准
  RUN,                ///< 常规控制，按键生效
};

/**
 * @brief 靶车控制模块： yaw 轴的速度环控制和传动轴的摩擦前馈和速度环控制
 *
 */
class TargetCar
{
 public:
  /**
   * @brief 靶车配置参数。
   *        Gimbal configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_yaw;  ///< yaw 速度环 PID
    ///< Yaw velocity PID
    LibXR::PID<float>::Param pid_slide;  ///< slide 速度环 PID
    ///< slide velocity PID
  };

  /**
   * @brief 构造 TargetCar，创建控制线程并注册模式事件。
   *        Construct Target, create the control thread and register the mode events.
   *
   * @param motor_yaw yaw 轴电机。
   *                  yaw axis motor.
   * @param motor_slide slide 轴电机。
   *                  slide axis motor.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  TargetCar(Motor& motor_yaw, Motor& motor_slide, LibXR::GPIO& key,
         const Param& param = {.task_stack_depth = 2048,
                               .pid_yaw = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},
                               .pid_slide = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},

                        })
      : pid_yaw_(param.pid_yaw),
        pid_slide_(param.pid_slide),
        motor_yaw_(&motor_yaw),
        motor_slide_(&motor_slide),
        key_(&key)
  {
        last_online_time_ = LibXR::Timebase::GetMicroseconds();//初始化last_online_time_,防止第一次i积分出现奇怪的值
        //线程函数,priority 线程优先级 / Thread priority,this传给线程的对象，线程函数
        thread_.Create(this, ThreadFunc, "TargetCarThread", param.task_stack_depth, LibXR::Thread::Priority::HIGH);
        //触发状态改变事件

  };

  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 2 ms 执行一轮 Update、 Control。
   *        Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 2 ms.
   *        Update 刷新两个电机的反馈
   * @param TargetCar TargetCar 实例指针。
   *               Pointer to the TargetCar instance.
   */

  static void ThreadFunc(TargetCar* targetcar)
  {
    while (true)
    {
      targetcar->Update();//每轮刷新把CAN对列里的反馈解出来
      targetcar->Control();//control
      LibXR::Thread::Sleep(2);
    }
  };

  /**
   * @brief 刷新电机反馈与采样间隔
   *
   */
  void Update()
  {
    motor_yaw_->Update();   //调用motor_yaw_ 指向的对象的 Update函数
    motor_slide_->Update();  //调用motor_slide_ 指向的对象的 Update函数

    motor_yaw_feedback_ = motor_yaw_->GetFeedback();//获取电机最近一次反馈解码后的结构体，内部包含velocity（转速），电机侧rpm要除以19(减速比)
                                                    //omega(角速度)，rad/s,等于velocity*2pi/60,position(原始角度)，abs_angle(单圈角度周期量)
                                                    //torque(转矩电流换算)，temp(温度)，state(是否收到反馈，1=正常)，error_id(错误码)
    motor_slide_feedback_ = motor_slide_->GetFeedback();

    auto now = LibXR::Timebase::GetMicroseconds(); //读取当前时间，返回系统启动以来的微秒数（时间戳）
    this->dt_ = (now - this->last_online_time_).ToSecondf();
    this->last_online_time_ = now;
    //量程计算
    float angle = motor_slide_feedback_.position; //单圈变量,position为电机的单圈角度(0~2pi),转完一圈就回零
    if(!angle_init_)  //第一次测量
    {
      last_angle_ = angle;
      angle_init_  = true;
    }else
    {
      float d = angle -last_angle_;  //差分,这一次转了多少
      //补圈:意义转角很小的时候,刚好跨过了0/2pi的交接处,差值被算成了2pi
      if(d > 3.14159265f) d -= 6.2831853f;
      if(d < -3.14159265f) d += 6.2831853f;
      pos_ += d* 180.0f /3.14159265f;
      last_angle_ = angle;
    }

  }

  /**
   * @brief 处理按键输入
   *
   *
   */
  void Control()
  {
    Slide_Motor_State();
    bool key_level = !key_->Read();   // 按键按下为true,松开为false
    if(state_ == TargetCarEvent::RUN){
    if(key_level != key_state_){ //检测按键电平变化
      key_cnt_++;
      if(key_cnt_>= 4){    //大概8ms,确认按键确实按下
        key_state_ = key_level;  //将key_level的值给key_state_
        key_cnt_ = 0;
      if(!key_state_){  //松开的瞬间
        if(key_hold_cnt_<150){ //进入短按模式
         mode_++;
         if(mode_ > 4)
         {
          mode_=0;
         }
        target_yaw_rpm_ = Target_Yaw_Rpm[mode_];

        desired_slide_rpm_  = Target_Slide_Rpm[mode_];
        }

        key_hold_cnt_ = 0;
        long_active_ = false;
  }
}
  }

    if(key_state_){
    key_hold_cnt_ ++;
    if(key_hold_cnt_ >= 150){
    long_active_ = true;  //长按事件生效
     }
    }
  if(long_active_)
  {
    //传动加速
    //现在给的转速实际上是电机转子的转速，实际上平动的速度为 3000rpm/60/19*2pi*实际的皮带的半径
    //关于slide的加速，电机空载速度在1.65m/s到达上限（9250rpm),但是考虑到行程，现在最大差不多在300rpm左右
    if (desired_slide_rpm_ > 0)
    {
      desired_slide_rpm_ += 5.0f;
      if (desired_slide_rpm_ > 3000.0f)
      {
        desired_slide_rpm_ = 3000.0f;
      }
    }
    else if (desired_slide_rpm_ < 0)
    {
      desired_slide_rpm_ -= 5.0f;
      if (desired_slide_rpm_ < - 3000.0f)
      {
        desired_slide_rpm_ = - 3000.0f;
      }
    }
    //yaw轴加速
    if (target_yaw_rpm_> 0)
    {
      target_yaw_rpm_ += 5.0f;
      if (target_yaw_rpm_ >5000.0f)  // 满电流转子转速上限在6000rpm，对应输出轴 5.3 r/s (33 rad/s))
      {
        target_yaw_rpm_ = 5000.0f;
      }
    }
    else if (target_yaw_rpm_ < 0)
    {
      target_yaw_rpm_ -= 5.0f;
      if (target_yaw_rpm_ < -5000.0f)
      {
        target_yaw_rpm_ = -5000.0f;
      }
    }
}

  }

  //边界反向逻辑
    if(state_ == TargetCarEvent::RUN)
    {
    // target_slide_rpm_ = desired_slide_rpm_; //阶跃指令，中间没有过渡，真实的电机应该考虑加速度，但是没考虑

    if (total_deg_ > 0.0f && desired_slide_rpm_!= 0.0f)
    {
      float dist;
      if (desired_slide_rpm_ > 0.0f)  // 向右跑，目标是右端,右端是pos_最大端
      {
        dist = total_deg_ - pos_;
      }
      else  // 向左跑，目标是左端
      {
        dist = pos_;
      }
    //提前量：速度越快，提前越多
    float margin = fabs(desired_slide_rpm_)*6.0f*0.3f; //推算从多远开始反向，rpm=1r/min=6度/s,*6把每分钟转多少圈变成每分钟多少度，把rpm变成角度（1秒多少度）
    if(margin < 500.0f) margin = 500.0f;  //给margin添加下限，防止速度太低，值很离谱
    if(margin > total_deg_ * 0.13f) margin = total_deg_ * 0.13f;  //上限按行程比例，防止高速时余量吃光行程
    if(dist <= margin)   //到提前量就立刻反向
    {
      desired_slide_rpm_ = -desired_slide_rpm_;//大小不变，只是方向相反，直接反向靠pid拉住
      pid_slide_.Reset();
      // target_slide_rpm_ = desired_slide_rpm_;  //直接让电机反向是不对的
    }
    }
    //斜坡加速，不让实际的速度直接反向
    float diff = desired_slide_rpm_ - target_slide_rpm_;
    if(diff > accel_rpm_)  target_slide_rpm_ += accel_rpm_;
    else if (diff < -accel_rpm_) target_slide_rpm_ -= accel_rpm_;
    else                         target_slide_rpm_ = desired_slide_rpm_;
}

      float yaw_output = 0.0f;
      float slide_output = 0.0f;
      // 电机下发命令
      Solve(yaw_output, slide_output, target_yaw_rpm_, target_slide_rpm_, dt_);
      Motor::MotorCmd cmd{};
      cmd.mode = Motor::MODE_CURRENT;

      cmd.velocity = yaw_output;
      motor_yaw_->Control(cmd);

      cmd.velocity = slide_output;
      motor_slide_->Control(cmd);
    }

 private:
  LibXR::PID<float> pid_yaw_;
  LibXR::PID<float> pid_slide_;
  Motor* motor_yaw_;
  Motor* motor_slide_;

  Motor::Feedback motor_yaw_feedback_;
  Motor::Feedback motor_slide_feedback_;

  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  LibXR::Thread thread_;


  //按键参数部分
  bool key_state_ = false;  //上电默认按键为松开状态
  LibXR::GPIO* key_;
  uint16_t key_cnt_ = 0;  //按键计数，用于消抖
  bool long_active_ = false;  //按键长按标志位
  uint16_t key_hold_cnt_ = 0; //按键长按计数
  uint16_t mode_ = 0; //按键模式变量
  //按键模式表
  static constexpr float Target_Yaw_Rpm[5] ={0,300,300,-300,-300};
  static constexpr float Target_Slide_Rpm[5] ={0,-300,300,-300,300};//传动方向，参数为正向电机靠近
  float target_yaw_rpm_ =0.0f; //constexpr的意思是把数据写进flash,对于不变的量就应该用constexpr
  float target_slide_rpm_ = 0.0f;
  //传动行为变量
  TargetCarEvent state_ = TargetCarEvent::Homing_Left;//上电默认寻找位置
  //量程标定变量
  float pos_ = 0.0f ;//量程变量
  float total_deg_ = 0.0f;  // 量程标定常量,在Homing_Right模式标定作为参考,意义是就算机械状态发生变化,依旧抗打
  //速度方向变量
  uint16_t stall_cnt = 0;//堵转次数判定
  bool moved_ = false ; //检测是否真的在动
  //量程计算变量
  bool angle_init_ = false ;
  float last_angle_ = 0.0f;
  //反复逻辑变量
  float desired_slide_rpm_ = 0.0f; //期望速度=按键表的速度 + 加速的速度
  float accel_rpm_ = 20.0f;  //每2ms最多变20rpm
  uint16_t homing_cnt_ = 0;//堵转计时，长时间的堵转后会自己动

  /**
   * @brief 解算yaw轴和传动轴的速度环
   *
   * @param yaw_output yaw 轴输出。
   *                   yaw axis output.
   * @param slide_output slide 轴输出。
   *                   slide axis output.
   * @param  target_yaw_rpm 目标 yaw 转速
   *                         Target yaw rpm
   * @param target_slide_rpm 目标 slide 转速
   *                         Target slide rpm
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   */
  void Solve(float& yaw_output, float& slide_output, float target_yaw_rpm,
            float target_slide_rpm, float dt_)
  {
    yaw_output = pid_yaw_.Calculate(target_yaw_rpm, motor_yaw_feedback_.velocity, dt_);
    slide_output = pid_slide_.Calculate(target_slide_rpm, motor_slide_feedback_.velocity, dt_);
  }
    /**
   * @brief 传动电机状态判定
   */
  void Slide_Motor_State()
  {
    if (state_ == TargetCarEvent::Homing_Left) //上电就向左走
    {
      target_slide_rpm_ = -300.0f; //上电就向左走
      target_yaw_rpm_ = 0.0f;
      homing_cnt_++;
      if (fabs(motor_slide_feedback_.velocity) > 30.0f) //确实动起来了,不写的话,上电就是堵转
      {
       moved_ = true;
       stall_cnt = 0;
      }
      else if(moved_){
      stall_cnt++;
      }

      //堵转 或 超时都算到位,超时用于上电时车已经顶在左端、根本动不起来的情况
      if(stall_cnt >= 50||homing_cnt_ >= 10000)
      {
        pos_ = 0;
        stall_cnt = 0;
        moved_ = false;
        homing_cnt_ = 0;
        pid_slide_.Reset();
        state_ = TargetCarEvent::Homing_Right;
      }
    }
      else if (state_ == TargetCarEvent::Homing_Right){
      target_slide_rpm_ = 300.0f;  //反向
      target_yaw_rpm_ = 0.0f;
      homing_cnt_++;
      if (fabs(motor_slide_feedback_.velocity) >30.0f)  // 确实动起来了,不写的话,上电就是堵转
      {
        moved_ = true;
        stall_cnt = 0;
      }
      else if (moved_)
      {
        stall_cnt++;
      }

      //堵转 或 超时都算到位
      if (stall_cnt >= 50 || homing_cnt_ >= 10000)
      {
        stall_cnt = 0;
        moved_ = false;
        homing_cnt_ = 0;
        pid_slide_.Reset();
        target_slide_rpm_ = 0.0f;
        state_ = TargetCarEvent::RUN;
        total_deg_ = pos_ ;
      }
    }
  }
};
