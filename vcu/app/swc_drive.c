/* swc_drive.c —— 动力输出仲裁与 20ms 控制周期：允许输出判断、制动降额、油门缓升、前后驱分配、写 PWM
 * 由现有 2025VCU_最终验证版.c（CodeWarrior HCS08 已验证版）拆解而来（Phase-1 结构归位，行为不变）。
 * 层：应用层 SWC
 */
#include <hidef.h>
#include "derivative.h"
#include "../../vcu_api.h"

/* ============================ 20ms控制周期与PWM输出 ============================ */
/* 汇总所有允许输出动力的条件，避免安全判断散落在PWM计算中。 */
byte drive_output_allowed(void)
{
  /* The physical safety loop is never bypassed, including bench mode. */
  if(safety_loop_is_closed()==0)
    return 0;
  #if SAFETY_REQUIRE_BMS_FOR_DRIVE
  if(bms_data_age>=BMS_TIMEOUT_TICKS || bms_status_age>=BMS_TIMEOUT_TICKS)
    return 0;
#endif
#if SAFETY_BLOCK_BMS_NON_DRIVE
  /* 不再用BMS状态值作为动力输出门槛；保留BMS充电请求保护。 */
  if(bms_charging_request!=0)
    return 0;
#endif
#if SAFETY_REQUIRE_IMU_FOR_DRIVE
  if(imu_sensor_fault!=0)
    return 0;
#endif
#if MOTOR_BENCH_TEST_MODE
  /* 台架模式只绕过启动按钮；油门故障、制动故障和锁存仍切断PWM。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
#else
  /* 制动油门锁存只切断PWM，不清除start_bz，也不断开整车使能。 */
  if(ym_bz!=0 || brake_sensor_fault!=0 || brake_lock!=0 || brake_stage>=BRAKE_STAGE_FULL)
    return 0;
  if(start_bz!=0x3A || scs_bz!=0)
    return 0;
#endif
  return 1;
}

/* 轻微和部分制动按压力比例降低油门；制动和油门都超过50%时优先制动。 */
word apply_brake_derate(word requested_throttle)
{
  if(brake_stage==BRAKE_STAGE_NONE)
    return requested_throttle;

  if(brake_percent>=BRAKE_OVERLAP_PERCENT && requested_throttle>=BRAKE_OVERLAP_PERCENT)
    return 0;

  return (word)((ulong)requested_throttle*(100-brake_percent)/100);
}

/* 油门增加时按固定步长缓升，油门下降或保护触发时立即下降。 */
word ramp_throttle_toward(word current_throttle, word target_throttle)
{
  if(target_throttle<=current_throttle)
    return target_throttle;

  if((target_throttle-current_throttle)>THROTTLE_RAMP_UP_STEP_PERCENT)
    return current_throttle+THROTTLE_RAMP_UP_STEP_PERCENT;

  return target_throttle;
}

void process_control_20ms(void)
{
  if(ds_bz==0)
    return;

  /* 每消费一个20ms控制请求才更新一次倒档去抖，保证确认时间不受主循环速度影响。 */
  update_reverse_output();

#if PWM_FIXED_HALF_TEST_ONLY
  /* 固定半油门测试绕开油门输入，仅用于检查PWM和后级电压。 */
  ym_dq=50;
  front_cmd=50;
  rear_cmd=50;
  pwm1_set_split_percent(front_cmd,rear_cmd);
#else
  if(drive_output_allowed()!=0)
  {
    ym_mb=apply_brake_derate(X);
    ym_dq=ramp_throttle_toward(ym_dq,ym_mb);
    calc_front_rear_drive(ym_dq,&front_cmd,&rear_cmd);
    pwm1_set_split_percent(front_cmd,rear_cmd);
  }
  else
  {
    /* 任一安全条件失效都立即撤销PWM，不经过缓降。 */
    ym_dq=0;
    pwm1_set_split_percent(0,0);
  }
#endif

  /* 每次只消费一个20ms请求，剩余请求留到下一轮主循环。 */
  DisableInterrupts;
  if(ds_bz>0)
    ds_bz--;
  EnableInterrupts;
}

/*
 * calc_front_rear_drive()
 *
 * 作用：根据基础油门 base_percent 计算前后两路最终PWM百分比。
 *
 * 输入：
 *      base_percent   原始油门百分比，也就是原程序中的 ym_dq，范围0~100。
 *
 * 输出：
 *      *front_percent 前电机输出百分比。
 *      *rear_percent  后电机输出百分比。
 *
 * 当前重要状态：
 *      IMU_SPLIT_ENABLE 默认等于0，所以函数只会输出前后相同的值。
 *      这样做是因为当前0~5V油门更像“转速给定”，不适合直接按俯仰角分配。
 *
 * 如果以后启用 IMU_SPLIT_ENABLE=1：
 *      1. 先用 Pitch 俯仰角计算前后偏置；
 *      2. 再用 Roll 侧倾角做总油门降额；
 *      3. 最后把前后输出限制在0~100%。
 */
void calc_front_rear_drive(word base_percent, word *front_percent, word *rear_percent)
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
