#include "motor_3508.h"
#include "math.h"
#include "stdio.h"
#include "stm32f4xx_hal_can.h"
// 全局变量定义
Motor3508_PIDGroupTypeDef motor3508_pid;  // 初始化PID参数集合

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
    // 速度环PID参数（示例值，需根据电机特性调试）
    float speed_kp = 3.0f, speed_ki = 0.0f, speed_kd = 0.0f;
    // 角度环PID参数（级联控制，角度环输出作为速度环目标）
    float angle_kp = 5.0f, angle_ki = 0.0f, angle_kd = 0.15f;
    
    // 初始化所有电机的PID
    for (int i = 0; i < MOTOR_LOGIC_COUNT; i++) {
        // 速度环PID（位置式）
        motor3508_pid.speed_pid[i].mode = PID_POSITION;  // ??????????????0
        motor3508_pid.speed_pid[i].kp = speed_kp;
        motor3508_pid.speed_pid[i].ki = speed_ki;
        motor3508_pid.speed_pid[i].kd = speed_kd;
        motor3508_pid.speed_pid[i].max_out = PWM_MAX;  // 输出限幅±16384
        motor3508_pid.speed_pid[i].max_iout = 1000.0f; // 积分限幅，防饱和
        
        // 角度环PID（位置式）
        motor3508_pid.angle_pid[i].mode = PID_POSITION;
        motor3508_pid.angle_pid[i].kp = angle_kp;
        motor3508_pid.angle_pid[i].ki = angle_ki;
        motor3508_pid.angle_pid[i].kd = angle_kd;
        motor3508_pid.angle_pid[i].max_out = 3000.0f;   // 角度环输出作为速度目标（dps）
        motor3508_pid.angle_pid[i].max_iout = 0.0f;    // 角度环一般不启用积分
        
		
		
		
		motor3508_pid.angle_pid[4].kp =0;		
		
    }
}

/**
 * @brief  速度环PID计算
 * @param  pid: PID句柄
 * @param  target: 目标速度（dps）
 * @param  feedback: 实际速度（dps）
 * @retval PID输出（PWM）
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
        motor3508_group.motors[i].output = Motor3508_SpeedPID_Calc(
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
    // ????ID7?8??????????????????????
    if (i != 5 && i != 6 && i != 7 && i != 8 && i != 9 && i != 10 && i != 11) {
        continue;
    }

        Motor3508_HandleTypeDef* motor = &motor3508_group.motors[i];
        PID_HandleTypeDef* angle_pid = &motor3508_pid.angle_pid[i];
        PID_HandleTypeDef* speed_pid = &motor3508_pid.speed_pid[i];
        
        // 1. 角度环计算：目标角度→速度目标
        float speed_target = Motor3508_AnglePID_Calc(angle_pid, motor->target_angle, motor->total_ecd * 360.0f / ENCODER_MAX);
        
        if (speed_target > 3000.0f) speed_target = 3000.0f;
        else if (speed_target < -3000.0f) speed_target = -3000.0f;
        // 2
        if (fabsf(angle_pid->error[0]) < 3.0f) {
            motor->target_speed = 0;
            motor->output = 0;
            continue;
        }
        motor->target_speed = (int16_t)speed_target;
        
        // 2. 速度环计算：速度目标→PWM输出
        motor->output = (int16_t)Motor3508_SpeedPID_Calc(speed_pid, motor->target_speed, motor->speed);
        
        // 3. PWM输出限幅（防止超出电调范围）
        if (motor->output > PWM_MAX) motor->output = PWM_MAX;
        if (motor->output < PWM_MIN) motor->output = PWM_MIN;
    }
    Motor3508_Send_All_Cmd();
}

