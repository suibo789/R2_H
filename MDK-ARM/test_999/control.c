

#include "control.h"




extern uint8_t mode_666;
void SystemMonitorTaskFunction(void *argument)
{
  /* USER CODE BEGIN SystemMonitorTaskFunction */
  // 1. 底盘物理参数（根据实际机械结构填写，单位：m）
  #define WHEEL_RADIUS   0.076f   // 轮子半径
    #define WHEEL_ROT_RADIUS        0.347f        //旋转半径

  // 2. 控制参数（调试用，单位：转换系数）
  #define MAX_LINEAR_SPEED  1.0f   // 最大线速度（m/s，如前进/平移）
  #define MAX_ANGULAR_SPEED 2.0f   // 最大旋转角速度（rad/s）
  #define RC_MID            991   // 遥控器通道中点值

  // 3. 电机方向修正（1:正转，-1:反转，根据接线调整）
  const int8_t MOTOR_DIR[4] = {1, -1, 1, -1};  // [左前, 右前, 左后, 右后]

  // 4. 遥控器通道映射（根据实际遥控器定义）
  #define CH_VX 1   // 前后速度通道（ch[1]）
  #define CH_VY 0   // 左右平移通道（ch[0]）
  #define CH_VW 2   // 旋转角速度通道（ch[2]）

  // 临时变量
  float vx, vy, vw;                  // 底盘三自由度速度（m/s, m/s, rad/s）
  float wheel_speed[4];              // 四个轮子的目标线速度（m/s）
  int16_t motor_target_speed[4];     // 四个电机的目标转速（dps）

  for(;;)
  {
    if(mode_666)  // 遥控器控制模式
    {
      // --------------------------
      // 步骤1：读取遥控器通道并映射为vx、vy、vw
      // --------------------------
      // 通道值范围：1000~2000，转换为[-1,1]归一化值
      float rc_vx = (ch[CH_VX] - RC_MID) / 500.0f;  // 前后比例（-1~1）
      float rc_vy = (ch[CH_VY] - RC_MID) / 500.0f;  // 左右平移比例（-1~1）
      float rc_vw = (ch[CH_VW] - RC_MID) / 500.0f;  // 旋转比例（-1~1）

      // 映射为实际速度（乘以最大速度限制）
      vx = rc_vx * MAX_LINEAR_SPEED;    // 前后速度（正：前，负：后）
      vy = rc_vy * MAX_LINEAR_SPEED;    // 左右平移速度（正：右，负：左）
      vw = rc_vw * MAX_ANGULAR_SPEED;   // 旋转角速度（正：顺时针，负：逆时针）


      // --------------------------
      // 步骤2：计算四个轮子的目标线速度（m/s）
      // 麦克纳姆轮速度分配公式（核心！）
      // --------------------------
     
      wheel_speed[0] = vx - vy - vw * WHEEL_ROT_RADIUS;  // 左前
      wheel_speed[1] = vx + vy + vw * WHEEL_ROT_RADIUS;  // 右前
      wheel_speed[2] = vx + vy - vw * WHEEL_ROT_RADIUS;  // 左后
      wheel_speed[3] = vx - vy + vw * WHEEL_ROT_RADIUS;  // 右后


      // --------------------------
      // 步骤3：将轮子线速度转换为电机转速（dps）
      // 公式：转速(dps) = (线速度(m/s) / 轮子周长(m)) * 360(dps)
      // 轮子周长 = 2 * π * 轮子半径
      // --------------------------
      const float WHEEL_CIRCUMFERENCE = 2 * 3.14159f * WHEEL_RADIUS;  // 轮子周长(m)
      for(int i=0; i<4; i++)
      {
        // 线速度→转速（dps）：(m/s) / (m/圈) = 圈/s → ×360 = 度/s
        motor_target_speed[i] = (int16_t)(wheel_speed[i] / WHEEL_CIRCUMFERENCE * 360.0f);
        
        // 方向修正（根据电机安装方向）
        motor_target_speed[i] *= MOTOR_DIR[i];
        
        // 限制最大转速（保护电机）
        if(motor_target_speed[i] > 5000) motor_target_speed[i] = 5000;
        else if(motor_target_speed[i] < -5000) motor_target_speed[i] = -5000;
      }


      // --------------------------
      // 步骤4：设置电机目标速度
      // --------------------------
      motor3508_group.motor1.target_speed = motor_target_speed[0];  // 左前
      motor3508_group.motor2.target_speed = motor_target_speed[1];  // 右前
      motor3508_group.motor3.target_speed = motor_target_speed[2];  // 左后
      motor3508_group.motor4.target_speed = motor_target_speed[3];  // 右后


      // --------------------------
      // 调试信息（串口打印）
      // --------------------------
      printf("vx:%.2f, vy:%.2f, vw:%.2f | ", vx, vy, vw);
      printf("LF:%d, RF:%d, LR:%d, RR:%d\r\n",
             motor_target_speed[0], motor_target_speed[1],
             motor_target_speed[2], motor_target_speed[3]);
    }
    else
    {
      // 非遥控器模式：停止所有电机
      motor3508_group.motor1.target_speed = 0;
      motor3508_group.motor2.target_speed = 0;
      motor3508_group.motor3.target_speed = 0;
      motor3508_group.motor4.target_speed = 0;
    }

    osDelay(10);  // 10ms周期更新（与电机控制周期同步）
  }
  /* USER CODE END SystemMonitorTaskFunction */
}
