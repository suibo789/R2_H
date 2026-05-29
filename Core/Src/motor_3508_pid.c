#include "motor_3508.h"
#include "math.h"
#include "stdio.h"
#include "stm32f4xx_hal_can.h"
// 全局变量定义
Motor3508_PIDGroupTypeDef motor3508_pid;  // 初始化PID参数集合
#define ID6_ANGLE_SPEED_LIMIT 2150.0f   // ID6吸盘升降电机的位置环速度限幅
/**
 * @brief  限幅函数（宏定义）
 */
#define LIMIT(val, max, min) do { \
    if (val > max) val = max;     \
    else if (val < min) val = min; \
} while(0)



/**
 * @brief  PID参数初始化（速度环+角度环）
 */
void Motor3508_PID_Init(void) {
    // 通用速度环PID参数
    float speed_kp = 2.7f, speed_ki = 0.05f, speed_kd = 0.03f;
    // 通用角度环PID参数（默认值）
    float angle_kp = 4.8f, angle_ki = 0.0f, angle_kd = 0.10f;

    // 底盘电机(ID1-ID4)速度环专用参数，数组顺序对应ID1、ID2、ID3、ID4。
    float chassis_speed_kp[4] = {12.0f, 11.0f, 12.0f, 14.0f};
    float chassis_speed_ki[4] = {0.05f, 0.05f, 0.05f, 0.05f};
    float chassis_speed_kd[4] = {0.02f, 0.02f, 0.02f, 0.02f};
    float chassis_speed_max_iout[4] = {1000.0f, 1000.0f, 1000.0f, 1000.0f};
    float chassis_speed_max_out[4] = {
        MOTOR_CAN_CMD_MAX,
        MOTOR_CAN_CMD_MAX,
        MOTOR_CAN_CMD_MAX,
        MOTOR_CAN_CMD_MAX
    };

    // 位置环电机(ID6吸盘升降电机、ID7武器头夹爪抬升电机及 ID8-ID12)
    // 这一组适度增强了抗负载能力：内环补一点积分，外环放宽速度给定上限。
    float pos_speed_kp = 2.0f, pos_speed_ki = 0.015f, pos_speed_kd = 0.0f;
    float pos_angle_kp = 3.2f, pos_angle_ki = 0.0f, pos_angle_kd = 0.03f;
    
    // 初始化所有电机的PID
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
        // 速度环PID（位置式）
        motor3508_pid.speed_pid[i].mode = PID_POSITION;
        motor3508_pid.speed_pid[i].kp = speed_kp;
        motor3508_pid.speed_pid[i].ki = speed_ki;
        motor3508_pid.speed_pid[i].kd = speed_kd;
        motor3508_pid.speed_pid[i].max_out = MOTOR_CAN_CMD_MAX;
        motor3508_pid.speed_pid[i].max_iout = 1000.0f;
        
        // 角度环PID（位置式）
        motor3508_pid.angle_pid[i].mode = PID_POSITION;
        motor3508_pid.angle_pid[i].kp = angle_kp;
        motor3508_pid.angle_pid[i].ki = angle_ki;
        motor3508_pid.angle_pid[i].kd = angle_kd;
        motor3508_pid.angle_pid[i].max_out = 3000.0f;
        motor3508_pid.angle_pid[i].max_iout = 0.0f;
    }

    // ID1-ID4底盘速度环单独配置
    for (int i = 0; i <= 3; i++) {
        motor3508_pid.speed_pid[i].kp = chassis_speed_kp[i];
        motor3508_pid.speed_pid[i].ki = chassis_speed_ki[i];
        motor3508_pid.speed_pid[i].kd = chassis_speed_kd[i];
        motor3508_pid.speed_pid[i].max_iout = chassis_speed_max_iout[i];
        motor3508_pid.speed_pid[i].max_out = chassis_speed_max_out[i];
    }

    // ID6吸盘升降电机、ID7武器头夹爪抬升电机及 ID8-ID12 角度环专用参数（更柔和，减少回跳）
    for (int i = 5; i <= 11; i++) {
        motor3508_pid.speed_pid[i].kp = pos_speed_kp;
        motor3508_pid.speed_pid[i].ki = pos_speed_ki;
        motor3508_pid.speed_pid[i].kd = pos_speed_kd;
        motor3508_pid.speed_pid[i].max_iout = 1200.0f;

        motor3508_pid.angle_pid[i].kp = pos_angle_kp;
        motor3508_pid.angle_pid[i].ki = pos_angle_ki;
        motor3508_pid.angle_pid[i].kd = pos_angle_kd;
        motor3508_pid.angle_pid[i].max_out = 2200.0f;
    }

    // ID6吸盘升降电机单独增强：优先保证“带得动”。
    motor3508_pid.speed_pid[5].kp = 6.0f;
    motor3508_pid.speed_pid[5].ki = 0.08f;
    motor3508_pid.speed_pid[5].kd = 0.0f;
    motor3508_pid.speed_pid[5].max_iout = 8000.0f;
    motor3508_pid.speed_pid[5].max_out = MOTOR_CAN_CMD_MAX;

    motor3508_pid.angle_pid[5].kp = 5.0f;
    motor3508_pid.angle_pid[5].ki = 0.0f;
    motor3508_pid.angle_pid[5].kd = 0.05f;
    motor3508_pid.angle_pid[5].max_out = 6000.0f;
    motor3508_pid.angle_pid[5].max_iout = 0.0f;

    motor3508_pid.angle_pid[4].kp = 0.0f;  // ID5小轮电机固定为速度环
}

/**
 * @brief  速度环PID计算
 * @param  pid: PID句柄
 * @param  target: 目标速度（dps）
 * @param  feedback: 实际速度（dps）
 * @retval PID输出（CAN电流指令）
 */
float Motor3508_SpeedPID_Calc(PID_HandleTypeDef *pid, int16_t target, int16_t feedback) {
    if (pid == NULL) return 0.0f;

    // 更新目标与反馈
    pid->target = target;
    pid->feedback = feedback;

    // 计算当前误差
    pid->error[2] = pid->error[1];  // 上上次误差
    pid->error[1] = pid->error[0];  // 上次误差
    pid->error[0] = pid->target - pid->feedback;  // 当前误差

    // 位置式PID计算
    if (pid->mode == PID_POSITION) {
        pid->p_out = pid->kp * pid->error[0];
        pid->i_out += pid->ki * pid->error[0];
        pid->d_out = pid->kd * (pid->error[0] - pid->error[1]);

        // 积分限幅
        LIMIT(pid->i_out, pid->max_iout, -pid->max_iout);

        // 总输出
        pid->output = pid->p_out + pid->i_out + pid->d_out;
        LIMIT(pid->output, pid->max_out, -pid->max_out);
    }

    return pid->output;
}

/**
 * @brief  角度环PID计算（输出作为速度环目标）
 * @param  pid: PID句柄
 * @param  target: 目标角度（总编码器值）
 * @param  feedback: 实际角度（总编码器值）
 * @retval 目标速度（dps）
 */
float Motor3508_AnglePID_Calc(PID_HandleTypeDef *pid, int32_t target, int32_t feedback) {
    if (pid == NULL) return 0.0f;

    pid->target = target;
    pid->feedback = feedback;

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->error[0] = pid->target - pid->feedback;

    // 位置式PID计算
    if (pid->mode == PID_POSITION) {
        pid->p_out = pid->kp * pid->error[0];
        pid->i_out += pid->ki * pid->error[0];
        pid->d_out = pid->kd * (pid->error[0] - pid->error[1]);

        LIMIT(pid->i_out, pid->max_iout, -pid->max_iout);
        pid->output = pid->p_out + pid->i_out + pid->d_out;
        LIMIT(pid->output, pid->max_out, -pid->max_out);
    }

    return pid->output;
}

/**
 * @brief  计算总编码器值（处理0~8191溢出）
 * @param  motor: 电机句柄
 */
void Motor3508_CalcTotalECD(Motor3508_HandleTypeDef *motor) {
    if (motor == NULL) return;

    // 初始化：第一次运行记录初始值
    if (motor->init_flag == 0) {
        motor->last_ecd = motor->ecd;
        motor->total_ecd = 0;
        motor->init_flag = 1;
        return;
    }

    // 计算编码器增量
    int16_t delta = motor->ecd - motor->last_ecd;
    // 处理溢出（正转溢出：8191→0，增量应为+1；反转溢出：0→8191，增量应为-1）
    if (delta > ENCODER_MAX / 2) {
        delta -= ENCODER_MAX;
    } else if (delta < -ENCODER_MAX / 2) {
        delta += ENCODER_MAX;
    }

    // 累加总编码器值
    motor->total_ecd += delta;
    motor->last_ecd = motor->ecd;  // 更新上次值
}

/**
 * @brief  12电机速度控制主函数（周期10ms调用）
 */
void Motor3508_SpeedControl(void) {
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
        motor3508_group.motors[i].can_cmd = Motor3508_SpeedPID_Calc(
            &motor3508_pid.speed_pid[i],
            motor3508_group.motors[i].target_speed,
            motor3508_group.motors[i].speed
        );
    }

    Motor3508_Send_All_Cmd();
}

/**
 * @brief  角度控制主函数（级联PID：角度环→速度环）
 */
void Motor3508_AngleControl(void) {
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
    // 仅 ID6吸盘升降电机、ID7武器头夹爪抬升电机及 ID8-ID12 使用角度环控制
    if (i != 5 && i != 6 && i != 7 && i != 8 && i != 9 && i != 10 && i != 11) {
        continue;
    }

        Motor3508_HandleTypeDef* motor = &motor3508_group.motors[i];
        PID_HandleTypeDef* angle_pid = &motor3508_pid.angle_pid[i];
        PID_HandleTypeDef* speed_pid = &motor3508_pid.speed_pid[i];
        
        // 1. 角度环计算：目标角度→速度目标
        float speed_target = Motor3508_AnglePID_Calc(angle_pid, motor->target_angle, motor->total_ecd * 360.0f / ENCODER_MAX);
        
        if (i == 5) {
            if (speed_target > ID6_ANGLE_SPEED_LIMIT) speed_target = ID6_ANGLE_SPEED_LIMIT;
            else if (speed_target < -ID6_ANGLE_SPEED_LIMIT) speed_target = -ID6_ANGLE_SPEED_LIMIT;
        } else {
            if (speed_target > 3500.0f) speed_target = 3500.0f;
            else if (speed_target < -3500.0f) speed_target = -3500.0f;
        }

        // 2. 小误差区清空速度环残留，避免目标点附近来回回跳
        if (fabsf(angle_pid->error[0]) < 4.0f) {
            motor->target_speed = 0;
            speed_pid->i_out = 0.0f;
            speed_pid->error[0] = 0.0f;
            speed_pid->error[1] = 0.0f;
            speed_pid->error[2] = 0.0f;
            continue;
        }

        // 3. 级联输出：角度环只更新速度目标，速度环统一在Motor3508_SpeedControl里执行一次
        motor->target_speed = (int16_t)speed_target;
    }
}




