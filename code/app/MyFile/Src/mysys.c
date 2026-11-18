
#include "mysys.h"
#include "mymotorbdc.h"
#include "mymotorencoder.h"
#include "myservos.h"
#include "i2c_ex.h"
#include "pid.h"

int8_t speed[4];
volatile int8_t motor_throttle[4];
extern volatile int32_t encoder_raw[4]; 

pid_pos_t pid_pos[4];
pid_pos_t pid_speed[4];

/*
   |  0  |       1     |      2     |     3      |    4, 5, 6, 7  |          8         |     9    |    10   |    11   |     12      |          
   | mod |  position-p | position-i | position-d | position-point | position-max-speed |  speed-p | speed-i | speed-d | speed-point | 
*/
volatile uint8_t config[4][13];

// speed (20ms speed)
void SpeedUpdate()
{
    static uint32_t next_update_time = 0;
    static int32_t encoder_last[4] = {0, 0, 0, 0};
    if(next_update_time < HAL_GetTick())
    {
        next_update_time = HAL_GetTick() + 20;
        for(uint8_t i = 0; i < 4; i++)
        {
            speed[i] = (encoder_raw[i] - encoder_last[i]);
            encoder_last[i] = encoder_raw[i];
        }
    }
}

// config[pos][4..7] is the position setpoint, but the 13-byte config rows make
// it unaligned for pos 1..3. Cortex-M0 hard-faults on unaligned word loads
// (the Keil-built factory firmware got away with it), so assemble it bytewise.
static int32_t GetPositionPoint(uint8_t pos)
{
    return (int32_t)((uint32_t)config[pos][4] |
                     ((uint32_t)config[pos][5] << 8) |
                     ((uint32_t)config[pos][6] << 16) |
                     ((uint32_t)config[pos][7] << 24));
}

void PositionPID(uint8_t pos)
{
    static uint32_t next_update_time_pos[4] = { 0, 0, 0, 0};
    int32_t out_data = 0;

    if(next_update_time_pos[pos] < HAL_GetTick())
    {
        next_update_time_pos[pos] = HAL_GetTick() + 10;
        int32_t position_point = GetPositionPoint(pos);
        int32_t error = position_point - encoder_raw[pos];
        if((error < 2) && (error > -2))
        {
            // At the target: duty 0 brakes. Clear the integral so it does not kick the
            // motor when the error next leaves the deadband, and keep ek1 current so the
            // derivative does not either.
            out_data = 0;
            pid_pos[pos].i_sum = 0;
            pid_pos[pos].ek1 = error;
        }
        else
        {
            // Integrate only while the proportional term alone does not already saturate
            // the output. During a long move the error is large and the integral would
            // otherwise wind up to its clamp and carry the motor past the target.
            int32_t p_term = (int32_t)(*pid_pos[pos].kp) * error;
            int32_t i_before = pid_pos[pos].i_sum;
            out_data = PIDPos(&pid_pos[pos], position_point, encoder_raw[pos]);
            if(p_term >= config[pos][8] || p_term <= -(int32_t)config[pos][8])
            {
                pid_pos[pos].i_sum = i_before;
            }
        }
        motor_throttle[pos] = CONSTRAIN(out_data, 0 - config[pos][8], config[pos][8]);
    }
}

void SpeedPID(uint8_t pos)
{
    static uint32_t next_update_time_speed[4] = { 0, 0, 0, 0};
    static int16_t last_speed[4] = {0, 0, 0, 0};

    int32_t out_data = 0;
    if(next_update_time_speed[pos] < HAL_GetTick())
    {
        next_update_time_speed[pos] = HAL_GetTick() + 20;
        if (*(int8_t *)&config[pos][12] == speed[pos] && *(int8_t *)&config[pos][12] == 0) {
            out_data = 0;
            motor_throttle[pos] = 0;
        }
        else {
            out_data = PIDPos(&pid_speed[pos], *(int8_t *)&config[pos][12], speed[pos]) / 5;
            out_data = CONSTRAIN(out_data, -127, 127);
            motor_throttle[pos] = CONSTRAIN(out_data + motor_throttle[pos], -127, 127);
        }
    }
}

void InitMysys(void)
{
    for(uint8_t i = 0; i < 4; i++)
    {
        encoder_raw[i] = 0;
        motor_throttle[i] = 0;
        
        config[i][1] = 3;   // position-p
        config[i][2] = 1;   // position-i
        config[i][3] = 15;  // position-d
        config[i][8] = 127; // position max speed

        config[i][9] = 10;   // speed-p
        config[i][10] = 1;   // speed-i
        config[i][11] = 15;  // speed-d

        pid_pos[i].kp = (int8_t *)&config[i][1];
        pid_pos[i].ki = (int8_t *)&config[i][2];
        pid_pos[i].kd = (int8_t *)&config[i][3];

        pid_speed[i].kp = (int8_t *)&config[i][9];
        pid_speed[i].ki = (int8_t *)&config[i][10];
        pid_speed[i].kd = (int8_t *)&config[i][11];

        // The vendor clamp was +/-7 of a +/-127 output: with Kp 3, a disc a few counts
        // short of its target got a few percent of duty and stopped wherever friction won.
        // The full range lets the integral push through friction and hold against a load.
        pid_pos[i].i_max = 127;
        pid_pos[i].i_min = -127;

        pid_speed[i].i_min = -10;
        pid_speed[i].i_max = 10;
    }

    I2CAddReg(0x20, (uint8_t *)motor_throttle, 4, 8);
    I2CAddReg(0x30, (uint8_t *)encoder_raw, 16, 32);
    I2CAddReg(0x40, (uint8_t *)speed, 4, 8);

    I2CAddReg(0x50, (uint8_t *)config[0], 13, 8);
    I2CAddReg(0x60, (uint8_t *)config[1], 13, 8);
    I2CAddReg(0x70, (uint8_t *)config[2], 13, 8);
    I2CAddReg(0x80, (uint8_t *)config[3], 13, 8);
    
    I2CInit();
    InitMotorPwm();
    InitMotorEncoder();
    ServoInit();
}

void LoopMysys(void)
{
    uint8_t last_mode[4] = {0, 0, 0, 0};

    while(1)
    {
        ServoUpdate();
        SpeedUpdate();

        for(uint8_t i = 0; i < 4; i++)
        {
            // Entering position mode starts the loop clean. The integral and the last
            // error used to carry over from whenever the channel was last in position
            // mode, so the first tick could kick the motor.
            if(config[i][0] == 0x01 && last_mode[i] != 0x01)
            {
                pid_pos[i].i_sum = 0;
                pid_pos[i].ek1 = GetPositionPoint(i) - encoder_raw[i];
            }
            last_mode[i] = config[i][0];

            if(config[i][0] == 0x01)
            {
                PositionPID(i);
            }
            else if(config[i][0] == 0x02)
            {
                SpeedPID(i);
            }
        }

        SetMotorThrottle(PWM_M1, motor_throttle[0]);
        SetMotorThrottle(PWM_M2, motor_throttle[1]);
        SetMotorThrottle(PWM_M3, motor_throttle[2]);
        SetMotorThrottle(PWM_M4, motor_throttle[3]);
    }
}
