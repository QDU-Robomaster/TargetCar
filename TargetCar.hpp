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

#include <cstdlib>
#include <cstring>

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
  }

  /**
   * @brief 处理按键输入
   *
   *
   */
  void Control()
  {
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
        target_slide_rpm_ = Target_Slide_Rpm[mode_];
        }
       key_hold_cnt_ = 0;
       long_active_ = false;
  }
}else key_cnt_ = 0;
    if(key_state_){
    key_hold_cnt_ ++;
    if(key_hold_cnt_ == 150){
    long_active_ = true;  //长按事件生效
     }
    }
  }
 }else{//上电之后让yaw电机不动，传动电机慢慢移动到定义的起始点
    target_yaw_rpm_ = 0.0f;
    target_slide_rpm_ = 300.0f;
 }
    float yaw_output = 0.0f;
    float slide_output = 0.0f;
    //电机下发命令
    Solve(yaw_output,slide_output,target_yaw_rpm_,target_slide_rpm_,dt_);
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
  static constexpr float Target_Slide_Rpm[5] ={0,300,-300,300,-300};
  float target_yaw_rpm_ =0.0f; //constexpr的意思是把数据写进flash,对于不变的量就应该用constexpr
  float target_slide_rpm_ =0.0f;
  //传动行为变量
  TargetCarEvent state_ = TargetCarEvent::RUN;//上电默认寻找位置
  //量程标定变量
  float pos_ = 0.0f ;//量程变量
  float total_deg_ = 0.0f;//量程标定量
  uint16_t stall_cnt = 0;//堵转计时判定
  bool moved_ = false ; //检测是否真的在动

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

    yaw_output = pid_yaw_.Calculate(target_yaw_rpm,
                                          motor_yaw_feedback_.velocity,dt_);
    slide_output = pid_slide_.Calculate(target_slide_rpm,
                                          motor_slide_feedback_.velocity,dt_);
  }
  //   /**
  //  * @brief 传动电机状态判定
  //  */
  // void Slide_Motor_State()
  // { 
   
  //   if(state_ == TargetCarEvent::Homing_Left){
  //     target_yaw_rpm_ =0.0f;
  //     target_slide_rpm_ = 100.0f;   //上电先向缓慢左端移动
  //     if(fabs(motor_slide_->GetFeedback().velocity) > 10){
  //     moved_ = true;stall_cnt = 0;
  //     else if(moved_)
  //     {
  //       stall_cnt++;
  //       if(stall_cnt == 10)
  //       {
  //         pos_ = 0;
  //         target_slide_rpm_ = -100.0f;
  //         state_ = TargetCarEvent::Homing_Right;
  //       }
  //     }
  //     }
  //   }else if(state_ == TargetCarEvent::Homing_Right)
  //   {
  //   if(fabs(motor_slide_->GetFeedback().velocity) > 10){
  //   moved_ = true;
  //   if(moved_)
  //   {
  //   total_deg_ = pos_;
  //   pos_ = 0;
  //   state_ = TargetCarEvent::RUN;

  //   }
  //   }
  // }
};

