#ifndef _MOTOR_H_
#define _MOTOR_H_

#include "main.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

void wheel_dir(char wheel,uint16_t fangxiang);
void load_pwm(char wheel,int32_t pwm);
void pwm_limit(int32_t *load_pwmR,int32_t *load_pwmL);
int VelocityL(int SpeedL,int Speed);
int VelocityR(int SpeedR,int Speed);
int angle_pid(float aim_angle);
int loc_pid(int dis_err);
void load_speed(char wheel,int16_t speed);
void speed_limit (char wheel,int16_t speed);
int loc_pid_enhanced(int dis_err);
void xunji(void);
#endif
