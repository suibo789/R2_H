#ifndef __IMU_PID_H__
#define __IMU_PID_H__

#include <stdint.h>

/* ---------- Tunable PID Macros (easy to tune) ---------- */
#define IMU_PID_KP                   (0.00200f)
#define IMU_PID_KI                   (0.0000000f)
#define IMU_PID_KD                   (0.00000620f)

#define IMU_PID_OUTPUT_LIMIT_RAD_S   (5.0f)
#define IMU_PID_INTEGRAL_LIMIT       (70000.0f)

#define IMU_PID_ANGLE_MIN_CDEG       (-18000)
#define IMU_PID_ANGLE_MAX_CDEG       (18000)
#define IMU_PID_RC_CH3_FULL_SCALE    (600)
/* ch3(-600~600) -> target(-18000~18000), scale = 30 */
#define IMU_PID_RC_CH3_TO_CDEG_SCALE (30)
/* -------------------------------------------------------- */

void IMU_PID_Reset(void);
void IMU_PID_SetTargetCdeg(int16_t target_cdeg);
int16_t IMU_PID_GetTargetCdeg(void);
int16_t IMU_PID_GetLastErrorCdeg(void);

/* Debug helper: map RC ch3 raw value to target heading in centi-degree. */
int16_t IMU_PID_MapCh3ToTargetCdeg(int16_t ch3_raw);

/* Main update: input current yaw (centi-degree), output vw command (rad/s). */
float IMU_PID_UpdateYaw(int16_t yaw_now_cdeg, float dt_s);

#endif /* __IMU_PID_H__ */

