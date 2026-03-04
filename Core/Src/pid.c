#include "main.h"
#include "pid.h"
#include "elec391_533.h"
#include "VOFA.h"
#include <stdlib.h>

#define I_MAX  30.500f
#define I_MIN -30.500f

#define I_MAX_SPEED  50.500f
#define I_MIN_SPEED -50.500f

#define I_ON_ZONE_CLOSE 1.00f
#define I_ON_ZONE_START 10.0f

#define PWM_DEAD_ZONE 0
// 150 160: fric
#define PWM_DEAD_ZONE_OFFSET_MINUS 150
#define PWM_DEAD_ZONE_OFFSET_PLUS  150

#define DEAD_BAND 1.0f
#define SETTLE_BAND 1.2f

void pid_control_speed(void){

    int32_t pid_temp = 500;
    int32_t pid_pwm;

    err_speed = target_speed - speed;
    err_speed_acc += err_speed;
    
    if (err_speed_acc > I_MAX) err_speed_acc = I_MAX_SPEED;
    if (err_speed_acc < I_MIN) err_speed_acc = I_MIN_SPEED;

    pid_temp = Ki_speed * (target_speed/5900) * err_speed_acc + Kp_speed * err_speed + Kd_speed * (err_speed - err_speed_prev);
    err_speed_prev = err_speed;

    pid_temp = (int) (1000.0f * pid_temp / 12.0f);
    pid_temp += 1000;
    pid_temp /= 2;

    if(pid_temp > 1000){
        pid_pwm = 1000;
    }
    else if (pid_temp < 0){
        pid_pwm = 0;
    }
    else {
        pid_pwm = pid_temp;
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pid_pwm);
    // VOFA_JustFloat_Send(&huart1, speed, target_speed, (float)pid_pwm, 1, 2, 3);
    return;
}

void pid_control(void){

    float pout, dout, iout;
    float distance;
    int32_t speed_temp = 0;
    uint8_t i_flag;

    distance = location - start;

    err = target - location;

    if(err < SETTLE_BAND && err > -SETTLE_BAND){
        if(settle_count < SETTLE_TH) settle_count ++;
    }
    else {
        if(settle_count > 0) settle_count --;
    }

    if(settle_count == SETTLE_TH){
        BSP_LED_On(LED_GREEN);
    }
    else{
        BSP_LED_Off(LED_GREEN);
    }

    // PD: for begining, PID for almost there
    if ((err < I_ON_ZONE_CLOSE && err > -I_ON_ZONE_CLOSE) || (distance < I_ON_ZONE_START && distance > -I_ON_ZONE_START)) {
        err_acc += err;
        // limit for integrals
        if (err_acc > I_MAX) err_acc = I_MAX;
        if (err_acc < I_MIN) err_acc = I_MIN;
        i_flag = 1;
    } else {
        err_acc = 0;
        i_flag = 0;
    }

    pout = Kp * err;
    iout = i_flag * Ki * err_acc;
    dout = Kd * (err - err_prev);
    
    speed_temp = pout + iout + dout;

    // pwm limit
    if(speed_temp > 1300){
        target_speed = 1300;
    }
    else if (speed_temp < -1300){
        target_speed = -1300;
    }
    else {
        target_speed = speed_temp;
    }

        // Dead band
    if(err < DEAD_BAND && err > -DEAD_BAND){
        // err_acc = 0;
        target_speed = 0;
        // VOFA_JustFloat_Send(&huart1, (float)location, (float)target, 500.0, 0, 0, 0);
    }
    err_prev = err;

    VOFA_JustFloat_Send(&huart1, location, target, target_speed, err, err_acc, speed_temp);
    return;
}
