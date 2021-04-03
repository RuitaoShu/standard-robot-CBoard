/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       CATCH.c/h
  * @brief      CATCH control task,
  *             底盘控制任务
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *  V1.1.0     Nov-11-2019     RM              1. add CATCH power control
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef CATCH_TASK_H
#define CATCH_TASK_H
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "gimbal_task.h"
#include "pid.h"
#include "remote_control.h"
#include "user_lib.h"
#include "chassis_task.h"



//the channel num of controlling horizontal speed
//左右的遥控器通道号码
#define CATCH_Y_CHANNEL 0

//the channel num of controlling vertial speed 
//前后的遥控器通道号码
#define CATCH_X_CHANNEL 1

//in some mode, can use remote control to control rotation speed
//在特殊模式下，可以通过遥控器控制旋转
#define CATCH_WZ_CHANNEL 2

//the channel num of controlling vertial speed 
//左上角的遥控器通道号码
#define CATCH_INVOLUTION_CHANNEL 4

//in the beginning of task ,wait a time
//任务开始空闲一段时间
#define CATCH_TASK_INIT_TIME 201

//the channel of choosing catch mode,
//选择持球状态 开关通道号
#define CATCH_MODE_CHANNEL 0


//不跟随云台的时候 遥控器的yaw遥杆（max 660）转化成车体旋转速度的比例
#define CHASSIS_WZ_RC_SEN 0.01f

//CATCH task control time  2ms
//底盘任务控制间隔 2ms
#define CATCH_CONTROL_TIME_MS 2
//CATCH task control time 0.002s
//底盘任务控制间隔 0.002s
#define CATCH_CONTROL_TIME 0.002f
//CATCH control frequence, no use now.
//底盘任务控制频率，尚未使用这个宏
#define CATCH_CONTROL_FREQUENCE 500.0f
//CATCH 3508 max motor control current
//底盘3508最大can发送电流值
#define MAX_MOTOR_CAN_CURRENT 16000.0f
//press the key, chassis will swing
//底盘摇摆按键
#define SWING_KEY KEY_PRESSED_OFFSET_CTRL
//chassi forward, back, left, right key
//底盘前后左右控制按键
#define CATCH_FRONT_KEY KEY_PRESSED_OFFSET_W
#define CATCH_BACK_KEY KEY_PRESSED_OFFSET_S
#define CATCH_LEFT_KEY KEY_PRESSED_OFFSET_A
#define CATCH_RIGHT_KEY KEY_PRESSED_OFFSET_D


//m3508 rmp change to CATCH speed,
//m3508转化成底盘速度(m/s)的比例，
#define M3508_MOTOR_RPM_TO_VECTOR 0.000415809748903494517209f
#define CATCH_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR

//single CATCH motor max speed
//单个底盘电机最大速度
#define MAX_WHEEL_SPEED 4.0f
//CATCH forward or back max speed
//底盘运动过程最大前进速度
#define NORMAL_MAX_CATCH_SPEED_X 2.0f
//CATCH left or right max speed
//底盘运动过程最大平移速度
#define NORMAL_MAX_CATCH_SPEED_Y 1.5f

#define CATCH_WZ_SET_SCALE 0.1f

//CATCH motor speed PID
//持球电机速度环PID
#define M3505_MOTOR_SPEED_PID_KP 15000.0f
#define M3505_MOTOR_SPEED_PID_KI 10.0f
#define M3505_MOTOR_SPEED_PID_KD 0.0f
#define M3505_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT
#define M3505_MOTOR_SPEED_PID_MAX_IOUT 2000.0f


extern chassis_move_t chassis_move;


typedef enum
{
  CATCH_VECTOR_FOLLOW_GIMBAL_YAW,   //CATCH will follow yaw gimbal motor relative angle.持球会跟随云台相对角度
  CATCH_VECTOR_FOLLOW_CATCH_YAW,  //CATCH will have yaw angle(CATCH_yaw) close-looped control.持球有持球角度控制闭环
  
  CATCH_VECTOR_RAW,                 //control-current will be sent to CAN bus derectly.
  CATCH_VECTOR_NO_FOLLOW_YAW,       //CATCH will have rotation speed control. 持球有旋转速度控制

  CATCH_VECTOR_FOLLOW_CHASSIS,            //持球会跟随底盘状态
  CATCH_VECTOR_FOLLOW_ANGLE,              //持球会跟随角度传感器状态
  CATCH_VECTOR_FOLLOW_CHASSIS_AND_ANGLE,  //持球会跟随底盘和角度传感器的状态
} catch_mode_e;

typedef struct
{
  const motor_measure_t *catch_motor_measure;
  fp32 accel;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
} catch_motor_t;

typedef struct
{
   const chassis_move_t * p_chassis_move;
   const RC_ctrl_t *catch_RC;               //持球使用的遥控器指针, the point to remote control
  // const gimbal_motor_t *catch_left_motor;   //will use the relative angle of yaw gimbal motor to calculate the euler angle.底盘使用到yaw云台电机的相对角度来计算底盘的欧拉角.
  // const gimbal_motor_t *catch_right_motor; //will use the relative angle of pitch gimbal motor to calculate the euler angle.底盘使用到pitch云台电机的相对角度来计算底盘的欧拉角
  //const fp32 *catch_INS_angle;             //the point to the euler angle of gyro sensor.获取陀螺仪解算出的欧拉角指针
   catch_mode_e catch_mode;               //state machine. 持球控制状态机
   catch_mode_e last_catch_mode;          //last state machine.持球上次控制状态机
   catch_motor_t motor_catch[2];          //CATCH motor data.持球电机数据
   pid_type_def motor_speed_pid[2];             //motor speed PID.持球电机速度pid
   //pid_type_def catch_angle_pid;              //follow angle PID.底盘跟随角度pid

   //first_order_filter_type_t catch_cmd_slow_set_vx;  //use first order filter to slow set-point.使用一阶低通滤波减缓设定值
   //first_order_filter_type_t catch_cmd_slow_set_vy;  //use first order filter to slow set-point.使用一阶低通滤波减缓设定值

   fp32 vx;                          //CATCH vertical speed, positive means forward,unit m/s. 底盘速度 前进方向 前为正，单位 m/s
   fp32 vy;                          //CATCH horizontal speed, positive means letf,unit m/s.底盘速度 左右方向 左为正  单位 m/s
   fp32 wz;                          //CATCH rotation speed, positive means counterclockwise,unit rad/s.底盘旋转角速度，逆时针为正 单位 rad/s

   fp32 catch_left_angle;             //持球电机左侧的角度
   fp32 catch_right_angle;            //持球电机右侧的角度

   //并不是拿到底盘各个分量的速度就要直接拿来用的
   //在某些控制模式下，比如持球静止模式，即使我拿到了一个合适的底盘速度，我也要把它当成0去用
   fp32 vx_used;
   fp32 vy_used;
   fp32 wz_used; 

   fp32 vleft_set;                      //CATCH set vertical speed,positive means forward,unit m/s.底盘设定速度 前进方向 前为正，单位 m/s
   fp32 vright_set;                      //CATCH set horizontal speed,positive means left,unit m/s.底盘设定速度 左右方向 左为正，单位 m/s
  // fp32 wz_set;                      //CATCH set rotation speed,positive means counterclockwise,unit rad/s.底盘设定旋转角速度，逆时针为正 单位 rad/s
  // fp32 catch_relative_angle;      //the relative angle between CATCH and gimbal.底盘与云台的相对角度，单位 rad
  // fp32 catch_relative_angle_set;  //the set relative angle.设置相对云台控制角度
  // fp32 catch_yaw_set;             

  // fp32 vx_max_speed;  //max forward speed, unit m/s.前进方向最大速度 单位m/s
  // fp32 vx_min_speed;  //max backward speed, unit m/s.后退方向最大速度 单位m/s
  // fp32 vy_max_speed;  //max letf speed, unit m/s.左方向最大速度 单位m/s
  // fp32 vy_min_speed;  //max right speed, unit m/s.右方向最大速度 单位m/s
  // fp32 catch_yaw;   //the yaw angle calculated by gyro sensor and gimbal motor.陀螺仪和云台电机叠加的yaw角度
  // fp32 catch_pitch; //the pitch angle calculated by gyro sensor and gimbal motor.陀螺仪和云台电机叠加的pitch角度
  // fp32 catch_roll;  //the roll angle calculated by gyro sensor and gimbal motor.陀螺仪和云台电机叠加的roll角度

} catch_move_t;

/**
  * @brief          CATCH task, osDelay CATCH_CONTROL_TIME_MS (2ms) 
  * @param[in]      pvParameters: null
  * @retval         none
  */
/**
  * @brief          底盘任务，间隔 CATCH_CONTROL_TIME_MS 2ms
  * @param[in]      pvParameters: 空
  * @retval         none
  */
extern void catch_task(void const *pvParameters);

//返回x轴方向的速度
extern fp32 get_vx(void);

//返回y轴方向的速度
extern fp32 get_vy(void);

//返回z轴方向的速度
extern fp32 get_wz(void);

//extern const chassis_move_t *get_remote_chassis_point(void);

#endif
