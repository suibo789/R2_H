#include "IMU_PID.h"

static int16_t s_target_cdeg = 0;
static int16_t s_last_err_cdeg = 0;
static float s_integral = 0.0f;

static int16_t IMU_PID_ClampAngleCdeg(int32_t v)
{
    if (v > IMU_PID_ANGLE_MAX_CDEG) {
        return IMU_PID_ANGLE_MAX_CDEG;
    }
    if (v < IMU_PID_ANGLE_MIN_CDEG) {
        return IMU_PID_ANGLE_MIN_CDEG;
    }
    return (int16_t)v;
}

/* Keep error on shortest path in [-18000, 18000]. */
static int16_t IMU_PID_WrapErrorCdeg(int32_t err)
{
    while (err > IMU_PID_ANGLE_MAX_CDEG) {
        err -= 36000;
    }
    while (err < IMU_PID_ANGLE_MIN_CDEG) {
        err += 36000;
    }
    return (int16_t)err;
}

static float IMU_PID_ClampFloat(float v, float min_v, float max_v)
{
    if (v > max_v) {
        return max_v;
    }
    if (v < min_v) {
        return min_v;
    }
    return v;
}

void IMU_PID_Reset(void)
{
    s_last_err_cdeg = 0;
    s_integral = 0.0f;
}

void IMU_PID_SetTargetCdeg(int16_t target_cdeg)
{
    s_target_cdeg = IMU_PID_ClampAngleCdeg((int32_t)target_cdeg);
}

int16_t IMU_PID_GetTargetCdeg(void)
{
    return s_target_cdeg;
}

int16_t IMU_PID_GetLastErrorCdeg(void)
{
    return s_last_err_cdeg;
}

int16_t IMU_PID_MapCh3ToTargetCdeg(int16_t ch3_raw)
{
    int32_t ch = ch3_raw;
    if (ch > IMU_PID_RC_CH3_FULL_SCALE) {
        ch = IMU_PID_RC_CH3_FULL_SCALE;
    } else if (ch < -IMU_PID_RC_CH3_FULL_SCALE) {
        ch = -IMU_PID_RC_CH3_FULL_SCALE;
    }
    return (int16_t)(ch * IMU_PID_RC_CH3_TO_CDEG_SCALE);
}

float IMU_PID_UpdateYaw(int16_t yaw_now_cdeg, float dt_s)
{
    float derivative = 0.0f;
    float out;
    int16_t err_cdeg = IMU_PID_WrapErrorCdeg((int32_t)s_target_cdeg - (int32_t)yaw_now_cdeg);

    if (dt_s <= 0.0f) {
        dt_s = 0.01f;
    }

    /* Target=0 is treated as PID disabled mode. */
    if (s_target_cdeg == 0) {
        IMU_PID_Reset();
        return 0.0f;
    }

    s_integral += (float)err_cdeg * dt_s;
    s_integral = IMU_PID_ClampFloat(s_integral, -IMU_PID_INTEGRAL_LIMIT, IMU_PID_INTEGRAL_LIMIT);

    derivative = ((float)err_cdeg - (float)s_last_err_cdeg) / dt_s;

    out = IMU_PID_KP * (float)err_cdeg
        + IMU_PID_KI * s_integral
        + IMU_PID_KD * derivative;

    out = IMU_PID_ClampFloat(out, -IMU_PID_OUTPUT_LIMIT_RAD_S, IMU_PID_OUTPUT_LIMIT_RAD_S);
    s_last_err_cdeg = err_cdeg;
    return out;
}
