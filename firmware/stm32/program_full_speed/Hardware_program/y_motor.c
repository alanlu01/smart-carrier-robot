#include "y_motor.h"

#define motor_kp 0.2f
#define motor_kd 0.1f

/**
 * @简  述 电机PWM速度控制
 * @参  数 speed 电机转速数值，范围-7200~7200
 * @返回值 无
 */
void MOTOR_A_SetSpeed(int16_t speed)
{
	int16_t temp;

	temp = speed;

	if (temp > 7200)
		temp = 7200;
	if (temp < -7200)
		temp = -7200;

	if (temp > 0)
	{
		TIM_SetCompare1(TIM1, 7200);
		TIM_SetCompare2(TIM1, (7200 - temp));
	}
	else
	{
		TIM_SetCompare2(TIM1, 7200);
		TIM_SetCompare1(TIM1, (7200 + temp));
	}
}

/**
 * @简  述 电机PWM速度控制
 * @参  数 speed 电机转速数值，范围-7200~7200
 * @返回值 无
 */
void MOTOR_B_SetSpeed(int16_t speed)
{
	int16_t temp;

	temp = speed;

	if (temp > 7200)
		temp = 7200;
	if (temp < -7200)
		temp = -7200;

	if (temp > 0)
	{
		TIM_SetCompare3(TIM1, 7200);
		TIM_SetCompare4(TIM1, (7200 - temp));
	}
	else
	{
		TIM_SetCompare4(TIM1, 7200);
		TIM_SetCompare3(TIM1, (7200 + temp));
	}
}

/**
 * @简  述 电机PWM速度控制
 * @参  数 speed 电机转速数值，范围-7200~7200
 * @返回值 无
 */
void MOTOR_C_SetSpeed(int16_t speed)
{
	int16_t temp;

	temp = speed;

	if (temp > 7200)
		temp = 7200;
	if (temp < -7200)
		temp = -7200;

	if (temp > 0)
	{
		TIM_SetCompare1(TIM12, 7200);
		TIM_SetCompare2(TIM12, (7200 - temp));
	}
	else
	{
		TIM_SetCompare2(TIM12, 7200);
		TIM_SetCompare1(TIM12, (7200 + temp));
	}
}

/**
 * @简  述 电机PWM速度控制
 * @参  数 speed 电机转速数值，范围-7200~7200
 * @返回值 无
 */
void MOTOR_D_SetSpeed(int16_t speed)
{
	int16_t temp;

	temp = speed;

	if (temp > 7200)
		temp = 7200;
	if (temp < -7200)
		temp = -7200;

	if (temp > 0)
	{
		TIM_SetCompare1(TIM9, 7200);
		TIM_SetCompare2(TIM9, (7200 - temp));
	}
	else
	{
		TIM_SetCompare2(TIM9, 7200);
		TIM_SetCompare1(TIM9, (7200 + temp));
	}
}

