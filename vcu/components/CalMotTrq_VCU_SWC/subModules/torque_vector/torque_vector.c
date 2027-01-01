/* torque_vector.c —— [CalMotTrq] 前后驱扭矩分配子模块（对标 Purdue torque_vector）：
 * 当前 IMU_SPLIT_ENABLE=0 时前后同值；=1 时按俯仰角前后偏置 + 侧倾降额（原 calc_front_rear_drive）
 * ★ 本子模块是首批 Simulink 代码生成目标（模型 TorqueVector → 生成 TorqueVector_Step）
 * E-BAJA vcu Phase-1.5：components 四 SWC + scheduler 调度；行为与原 2025VCU 最终验证版等价。
 */
#include <hidef.h>
#include "derivative.h"
#include "../../../../vcu_api.h"

void TorqueVector_Step(word base_percent, word *front_percent, word *rear_percent)
{
/* 基础油门值，范围 0~100%，前后电机先以它作为共同输出基准。 */
word base;
/* 前电机最终油门百分比，经过姿态分配后再限制到 0~100%。 */
signed int front;
/* 后电机最终油门百分比，经过姿态分配后再限制到 0~100%。 */
signed int rear;

	/* 先把输入油门限幅到0~100，防止上游异常值导致PWM越界 */
	if(base_percent > 100) base_percent = 100;
	base = base_percent;

	/*
	 * 九轴故障采用降级运行，不切断动力：
	 * 传感器超时、未收到有效角度或数据无效时，取消前后分配，
	 * 将同一个有效油门目标同时送给两个电机。
	 */
	if(imu_sensor_fault!=0)
	{
		*front_percent = base;
		*rear_percent = base;
		return;
	}

#if IMU_SPLIT_ENABLE
	/*
	 * 只有收到过有效0x53角度帧且没有超时，才允许九轴参与分配。
	 * 如果传感器没接、停止输出或数据超时，则保持前后相同输出。
	 */
	if(imu_angle_valid && imu_age_ticks<=IMU_TIMEOUT_TICKS)
	{
/* 当前车身相对上电零点的俯仰角，单位为 0.1 度；正值表示车头上仰。 */
signed int pitch;
/* 当前车身相对上电零点的侧倾角绝对值，单位为 0.1 度；用于侧倾降额保护。 */
signed int roll_abs;
/* 前后电机油门偏置量，单位为百分点；正值或负值决定哪一路增加油门。 */
signed int bias;
/* 侧倾保护需要减少的总油门百分比，侧倾越大该值越大。 */
word derate_percent;
		/* 去掉上电零点，得到车身相对俯仰/侧倾角 */
		pitch = imu_pitch_deg10 - imu_pitch_zero_deg10;
		roll_abs = abs_sint(imu_roll_deg10 - imu_roll_zero_deg10);

		/*
		 * 侧倾保护：
		 * 侧倾角较大时，不再讨论前后分配，先把总油门降下来，降低侧翻风险。
		 */
		if(roll_abs > ROLL_DERATE_START_D10)
		{
			if(roll_abs >= ROLL_DERATE_FULL_D10)
				derate_percent = 100 - ROLL_MIN_OUTPUT_PERCENT;
			else
				derate_percent = (word)((ulong)(roll_abs - ROLL_DERATE_START_D10) * (100 - ROLL_MIN_OUTPUT_PERCENT) / (ROLL_DERATE_FULL_D10 - ROLL_DERATE_START_D10));

			base = (word)((ulong)base * (100 - derate_percent) / 100);
		}

		/*
		 * 俯仰分配：
		 * bias 是前后油门偏置量，单位是“百分点”。
		 * 例如 base=50、bias=10，则可能变成 前40/后60 或 前60/后40。
		 */
/* bias 是前后电机油门的偏置量，单位为百分点；没有坡度时为 0，前后电机保持相同油门。 */
bias = 0;
/* 车头上仰超过死区，按俯仰角逐渐增加后电机油门、减少前电机油门。 */
if(pitch > PITCH_DEADBAND_D10)
		{
			bias = (signed int)((long)(pitch - PITCH_DEADBAND_D10) * PITCH_MAX_BIAS_PERCENT / (PITCH_FULL_D10 - PITCH_DEADBAND_D10));
			if(bias > PITCH_MAX_BIAS_PERCENT) bias = PITCH_MAX_BIAS_PERCENT;
		}
/* 车头下俯超过死区，按俯仰角逐渐增加前电机油门、减少后电机油门。 */
else if(pitch < -PITCH_DEADBAND_D10)
		{
			bias = -(signed int)((long)(-pitch - PITCH_DEADBAND_D10) * PITCH_MAX_BIAS_PERCENT / (PITCH_FULL_D10 - PITCH_DEADBAND_D10));
			if(bias < -PITCH_MAX_BIAS_PERCENT) bias = -PITCH_MAX_BIAS_PERCENT;
		}

/* 选择上坡时的分配方向：配置为 1 时，正俯仰角让后电机多给油门。 */
/* 选择正俯仰角时的分配方向；当前配置表示上坡时后电机多给油门。 */
#if PITCH_POSITIVE_REAR_MORE
		front = (signed int)base - bias;
		rear  = (signed int)base + bias;
#else
		front = (signed int)base + bias;
		rear  = (signed int)base - bias;
#endif
	}
	else
#endif
	{
		front = (signed int)base;
		rear  = (signed int)base;
	}

	if(front < 0) front = 0;
	if(front > 100) front = 100;
	if(rear < 0) rear = 0;
	if(rear > 100) rear = 100;

	*front_percent = (word)front;
	*rear_percent = (word)rear;
}
