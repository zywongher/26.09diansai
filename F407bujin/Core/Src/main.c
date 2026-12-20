/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdio.h"
#include "Emm_V5.h"
#include "vision_protocol.h"
#include "key.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
	float filtered_position;
	float previous_position;
	float velocity;
	float velocity_reference;
	float velocity_reference_envelope;
	float stopping_distance;
	float integral_pulses;
	float previous_error;
	float command_pulses;
	uint32_t previous_tick;
	uint8_t initialized;
	uint8_t braking;
	uint8_t settled;
} BallBalanceController_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define X_middle          320


#define MOTOR_PULSES_PER_REV   3200L
#define ANGLE_LIMIT_DEG        17L

/* 3200 * 20 / 360 = 177脉冲，即实际限幅约为 +/-19.9度 */
#define ANGLE_LIMIT_PULSES \
    ((MOTOR_PULSES_PER_REV * ANGLE_LIMIT_DEG) / 360L)
#define MAX_ANGLE_PULSES ANGLE_LIMIT_PULSES

/*
 * Position-speed coupled controller.
 * The velocity reference follows v_ref = sqrt(2*a*distance), so the ball
 * accelerates when far away and is commanded to decelerate near the target.
 */
#define CTRL_POSITION_ALPHA          0.45f
#define CTRL_VELOCITY_ALPHA          0.25f
#define CTRL_PROFILE_ACCEL           220.0f
#define CTRL_MAX_BALL_SPEED          180.0f
#define CTRL_REF_ACCEL               300.0f
#define CTRL_MAX_MEASURED_SPEED      500.0f
#define CTRL_POSITION_GAIN           0.10f
#define CTRL_VELOCITY_GAIN           0.28f
#define CTRL_BRAKE_BOOST             1.60f
#define CTRL_BRAKE_ENTER_RATIO       0.85f
#define CTRL_BRAKE_EXIT_RATIO        0.55f
#define CTRL_CENTER_I_GAIN           0.35f
#define CTRL_CENTER_I_ZONE_PX        25.0f
#define CTRL_CENTER_I_SPEED_PX_S     35.0f
#define CTRL_CENTER_I_MAX_PULSES     6.0f
#define CTRL_CENTER_BAND_PX          4.0f
#define CTRL_CENTER_SPEED_PX_S       10.0f
#define CTRL_SETTLE_EXIT_BAND_PX     8.0f
#define CTRL_SETTLE_EXIT_SPEED_PX_S  25.0f
#define CTRL_OUTPUT_GAIN             1.50f
#define CTRL_MAX_COMMAND_STEP        8.0f
#define CTRL_DEFAULT_DT              0.033f
#define CTRL_MIN_DT                  0.010f
#define CTRL_MAX_DT                  0.100f

/* BASIC.cy currently carries the adjustable X set-point from vision. */
#define CTRL_TARGET_FROM_VISION_CY   1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static BallBalanceController_t balance_x;
static uint8_t control_debug_divider = 0;

__IO float cx ;          // 目标中心 X 坐标
__IO float target;

__IO uint8_t Dir_x;

__IO float Output_x;

	/* 角度限幅: 软件累计当前位置 (脉冲数, 回零后从0开始) */
	__IO int32_t current_angle_pulses = 0;

float pos = 0.0f, Motor_Cur_Pos = 0.0f;
double Motor_Cur_Angle = 0.0f;

/*
 * 软件估算的当前位置：
 *   0  = 回零位置
 *  正数 = dir=1方向（按你当前main.c的方向定义）
 *  负数 = dir=0方向
 */
uint16_t key;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void UART_SendStr(char *s)
{
    while (*s) HAL_UART_Transmit(&huart4, (uint8_t *)s++, 1, 10);
}


void UART_SendFloat(float f)
{
    char buf[32];
    sprintf(buf, "%.4f", f);
    UART_SendStr(buf);
}

static float Control_ClampFloat(float value, float minimum, float maximum)
{
	if(value > maximum)
	{
		return maximum;
	}
	if(value < minimum)
	{
		return minimum;
	}
	return value;
}

/*
 * Calculate the platform target position in motor pulses.
 *
 * Position term: points the platform toward the image target.
 * Velocity term: tracks a distance-dependent speed reference.
 * Braking term: increases damping when the measured stopping distance is
 *               greater than the remaining distance to the target.
 * Center integral: only compensates small static bias near the target.
 */
static int32_t BallBalance_Update(BallBalanceController_t *controller,
                                  float target_position,
                                  float measured_position,
                                  uint32_t tick)
{
	float dt;
	float raw_velocity;
	float error;
	float distance;
	float direction;
	float velocity_toward_target;
	float allowed_speed;
	float velocity_error;
	float velocity_gain;
	float reference_step;
	float effective_distance;
	float command;
	float command_change;

	if(controller->initialized == 0U)
	{
		controller->filtered_position = measured_position;
		controller->previous_position = measured_position;
		controller->previous_tick = tick;
		controller->previous_error = target_position - measured_position;
		controller->initialized = 1U;
		return 0;
	}

	dt = (float)(tick - controller->previous_tick) * 0.001f;
	controller->previous_tick = tick;

	if((dt < CTRL_MIN_DT) || (dt > CTRL_MAX_DT))
	{
		dt = CTRL_DEFAULT_DT;
	}

	controller->filtered_position +=
		CTRL_POSITION_ALPHA *
		(measured_position - controller->filtered_position);

	raw_velocity =
		(controller->filtered_position - controller->previous_position) / dt;
	controller->previous_position = controller->filtered_position;
	raw_velocity = Control_ClampFloat(
		raw_velocity,
		-CTRL_MAX_MEASURED_SPEED,
		CTRL_MAX_MEASURED_SPEED
	);

	controller->velocity +=
		CTRL_VELOCITY_ALPHA *
		(raw_velocity - controller->velocity);

	error = target_position - controller->filtered_position;
	distance = fabsf(error);

	/*
	 * Latch the stopped state with hysteresis.  A single dead band made image
	 * noise repeatedly enable opposite tilt commands around the target.
	 */
	if(controller->settled == 0U)
	{
		if((distance <= CTRL_CENTER_BAND_PX) &&
		   (fabsf(controller->velocity) <= CTRL_CENTER_SPEED_PX_S))
		{
			controller->settled = 1U;
			controller->integral_pulses = 0.0f;
		}
	}
	else if((distance >= CTRL_SETTLE_EXIT_BAND_PX) ||
	        (fabsf(controller->velocity) >= CTRL_SETTLE_EXIT_SPEED_PX_S))
	{
		controller->settled = 0U;
	}

	if(error > 0.0f)
	{
		direction = 1.0f;
	}
	else if(error < 0.0f)
	{
		direction = -1.0f;
	}
	else
	{
		direction = 0.0f;
	}

	/*
	 * This speed profile treats the image target as the end point on every
	 * frame. Far away it permits acceleration; near the target it reduces
	 * the allowed speed toward zero.
	 */
	/* Stop inside the centre band instead of planning to cross its centre. */
	effective_distance = distance - CTRL_CENTER_BAND_PX;
	if(effective_distance < 0.0f)
	{
		effective_distance = 0.0f;
	}
	allowed_speed = sqrtf(2.0f * CTRL_PROFILE_ACCEL * effective_distance);
	allowed_speed = Control_ClampFloat(
		allowed_speed,
		0.0f,
		CTRL_MAX_BALL_SPEED
	);
	controller->velocity_reference_envelope = direction * allowed_speed;

	/* Ramp acceleration, but apply a falling speed envelope immediately. */
	if(direction == 0.0f)
	{
		controller->velocity_reference = 0.0f;
	}
	else if((controller->velocity_reference * direction) < 0.0f)
	{
		/* Crossed the target: remove the old-direction demand first. */
		controller->velocity_reference = 0.0f;
	}
	else if(fabsf(controller->velocity_reference) < allowed_speed)
	{
		reference_step = CTRL_REF_ACCEL * dt;
		if(reference_step >
		   (allowed_speed - fabsf(controller->velocity_reference)))
		{
			reference_step =
				allowed_speed - fabsf(controller->velocity_reference);
		}
		controller->velocity_reference += direction * reference_step;
	}
	else
	{
		controller->velocity_reference =
			controller->velocity_reference_envelope;
	}

	velocity_toward_target = controller->velocity * direction;
	if(velocity_toward_target > 0.0f)
	{
		controller->stopping_distance =
			(velocity_toward_target * velocity_toward_target) /
			(2.0f * CTRL_PROFILE_ACCEL);
	}
	else
	{
		controller->stopping_distance = 0.0f;
	}

	/* Hysteresis prevents brake gain chatter around its threshold. */
	if(velocity_toward_target <= 0.0f)
	{
		controller->braking = 0U;
	}
	else if(controller->braking == 0U)
	{
		controller->braking =
			(uint8_t)(controller->stopping_distance >=
			          (CTRL_BRAKE_ENTER_RATIO * distance));
	}
	else if(controller->stopping_distance <
	        (CTRL_BRAKE_EXIT_RATIO * distance))
	{
		controller->braking = 0U;
	}

	velocity_error =
		controller->velocity_reference - controller->velocity;
	velocity_gain = CTRL_VELOCITY_GAIN;
	if(controller->braking != 0U)
	{
		velocity_gain *= CTRL_BRAKE_BOOST;
	}

	/* Reduce old-direction integral immediately after crossing the target. */
	if((error * controller->previous_error) < 0.0f)
	{
		controller->integral_pulses *= 0.25f;
	}

	/* Integral only handles small static bias near the center. */
	if((controller->settled == 0U) &&
	   (distance < CTRL_CENTER_I_ZONE_PX) &&
	   (fabsf(controller->velocity) < CTRL_CENTER_I_SPEED_PX_S) &&
	   (controller->braking == 0U))
	{
		controller->integral_pulses +=
			CTRL_CENTER_I_GAIN * error * dt;
		controller->integral_pulses = Control_ClampFloat(
			controller->integral_pulses,
			-CTRL_CENTER_I_MAX_PULSES,
			CTRL_CENTER_I_MAX_PULSES
		);
	}
	else
	{
		controller->integral_pulses *= 0.92f;
	}

	command =
		(CTRL_POSITION_GAIN * error) +
		(velocity_gain * velocity_error) +
		controller->integral_pulses;

	/*
	 * Once settled, level the platform and clear the old integral.  The wider
	 * exit threshold above prevents vision noise from restarting the loop.
	 */
	if(controller->settled != 0U)
	{
		command = 0.0f;
		controller->integral_pulses = 0.0f;
		controller->velocity_reference = 0.0f;
		controller->braking = 0U;
	}

	/* Increase the complete controller output without changing P/I/D ratios. */
	command *= CTRL_OUTPUT_GAIN;

	command = Control_ClampFloat(
		command,
		-(float)MAX_ANGLE_PULSES,
		(float)MAX_ANGLE_PULSES
	);

	/* Limit platform-angle acceleration to avoid throwing the ball. */
	command_change = command - controller->command_pulses;
	command_change = Control_ClampFloat(
		command_change,
		-CTRL_MAX_COMMAND_STEP,
		CTRL_MAX_COMMAND_STEP
	);
	controller->command_pulses += command_change;
	controller->command_pulses = Control_ClampFloat(
		controller->command_pulses,
		-(float)MAX_ANGLE_PULSES,
		(float)MAX_ANGLE_PULSES
	);

	controller->previous_error = error;
	return (int32_t)lroundf(controller->command_pulses);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart4)
	{
		
	}
}

/*
 * 回零成功后调用，将软件位置与机械零点同步。
 */
#if 0
static void AngleLimit_Reset(void)
{
    motor_position_pulses = 0;
}

/*
 * 根据当前位置和方向，裁剪本次允许发送的脉冲数。
 *
 * 注意：本函数按你当前main.c中的方向关系编写：
 *   Output_x > 0 -> Dir_x = 1 -> 软件位置增加
 *   Output_x < 0 -> Dir_x = 0 -> 软件位置减少
 */
static uint32_t AngleLimit_ClampPulses(uint8_t dir,
                                       uint32_t requested_pulses)
{
    int32_t requested_step;
    int32_t allowed_step;
    int32_t predicted_position;

    requested_step = (dir == 1)
                   ? (int32_t)requested_pulses
                   : -(int32_t)requested_pulses;

    predicted_position = motor_position_pulses + requested_step;
    allowed_step = requested_step;

    if (predicted_position > ANGLE_LIMIT_PULSES)
    {
        allowed_step = ANGLE_LIMIT_PULSES - motor_position_pulses;
    }
    else if (predicted_position < -ANGLE_LIMIT_PULSES)
    {
        allowed_step = -ANGLE_LIMIT_PULSES - motor_position_pulses;
    }

    /*
     * 已在边界且仍想继续向外运动时，allowed_step为0。
     * 方向符号异常也拒绝发送，避免无符号转换后变成巨大脉冲。
     */
    if ((dir == 1 && allowed_step <= 0) ||
        (dir == 0 && allowed_step >= 0))
    {
        return 0;
    }

    /*
     * 先更新软件位置。
     * 更严谨的做法是在确认驱动器执行成功后再更新。
     */
    motor_position_pulses += allowed_step;

    return (uint32_t)((allowed_step >= 0)
                    ? allowed_step
                    : -allowed_step);
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_UART4_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT (&htim1);
  
  /* Position-speed controller state is zero-initialized globally. */
 


	Vision_UART_Init();  // 启动UART4视觉模块接收 (DMA + IDLE中断)

	__HAL_UART_CLEAR_IDLEFLAG(&huart2); 											// 清除IDLE标志
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE); 							// 使能串UART1 IDLE中断
  HAL_UART_Receive_DMA(&huart2, (uint8_t *)rxCmd, CMD_LEN); // 开启DMA接收模式
  /* USER CODE BEGIN WHILE */

/**********************************************************
***	上电延时500毫秒等待闭环初始化完毕
**********************************************************/	
	HAL_Delay(500);
	
///* ===== 上电初始化（只执行一次）===== */
//Emm_V5_Origin_Set_O(1, 1);           // 把当前位置设为原点，存入Flash
////while(rxFrameFlag == false); rxFrameFlag = false;

//	HAL_Delay(500);


/* ===== 之后每次需要回去 ===== */
UART_SendStr("Cal...\r\n");
rxFrameFlag = false;
Emm_V5_Origin_Trigger_Return(1, 0, 0); // 回原点（0=单圈就近回零）
while(rxFrameFlag == false);
rxFrameFlag = false;
UART_SendStr("CalSuccess\r\n");	

HAL_Delay(2000);
///**********************************************************
//***	位置模式：方向CW，速度1000RPM，加速度0（不使用加减速直接启动），脉冲数3200（16细分下发送3200个脉冲电机转一圈），相对运动
//**********************************************************/	
//  Emm_V5_Pos_Control(1, 0, 10, 0, 800, 0, 0);
//UART_SendStr("Moving...\r\n");	

//	while(rxFrameFlag == false) ;rxFrameFlag = false;
//UART_SendStr("MoveSuccess\r\n");	

//  HAL_Delay(2000);

///* ===== 之后每次需要回去 ===== */
//UART_SendStr("Cal...\r\n");	
//Emm_V5_Origin_Trigger_Return(1, 0, 0); // 回原点（0=单圈就近回零）

//while(rxFrameFlag == false); rxFrameFlag = false;
//UART_SendStr("CalSuccess\r\n");	

//  HAL_Delay(2000);

//位置清零，保证记录零点与位置零点一致
rxFrameFlag = false;
Emm_V5_Reset_CurPos_To_Zero(1);

	while(rxFrameFlag == false);
	rxFrameFlag = false;
	current_angle_pulses = 0;
UART_SendStr("MoveSuccess\r\n");

  HAL_Delay(2000);
 
/**********************************************************
***	读取电机实时位置
**********************************************************/	
  Emm_V5_Read_Sys_Params(1, S_CPOS);

while(rxFrameFlag == false); rxFrameFlag = false;

  HAL_Delay(2000);
  
/**********************************************************
***	校验地址、功能码、返回数据长度，校验成功则计算当前位置角度
**********************************************************/	
  if(rxCmd[0] == 1 && rxCmd[1] == 0x36 && rxCount == 8)
  {
    // 拼接成uint32_t类型
    pos = (uint32_t)(
                      ((uint32_t)rxCmd[3] << 24)    |
                      ((uint32_t)rxCmd[4] << 16)    |
                      ((uint32_t)rxCmd[5] << 8)     |
                      ((uint32_t)rxCmd[6] << 0)
                    );

    // 转换成角度
    Motor_Cur_Pos = (float)pos * 360.0f / 65536.0f;

    // 符号
    if(rxCmd[2]) { Motor_Cur_Pos = -Motor_Cur_Pos; }
	

	UART_SendStr ("CurAngle:");
	UART_SendFloat(Motor_Cur_Pos);
	UART_SendStr ("\r\n");
	
	
  }

//	Emm_V5_Pos_Control(&huart3,1, 1, 10, 0, 800, 0, 0);

  /* USER CODE END 2 */

  /* Infinite loop */

  /* USER CODE BEGIN WHILE */
              UART_SendStr("hl\n");
  while (1)
  {
//	  //按键测试
//	key = Key_GetNum();
////	 UART_SendStr("111\n");

//	if(key == 1)
//	{
//		UART_SendStr("111\n");
//	}else if(key ==2)
//	{
//		UART_SendStr ("222\n");
//	}
	  
	  
	  
//	  //pid测试
//		int pulses = (int)Output;  // PID 输出 = 脉冲数
//	
//	Emm_V5_Pos_Control(1, Dir, 10, 0, pulses, 0, 0);
//	while(rxFrameFlag == false); rxFrameFlag = false;
	  
	  
	 
	      /* ---- 读取视觉模块发来的数据 ---- */
    if (vision_frame_ready)                              // 收到一帧数据了？
    {
        vision_frame_ready = false;                      // 清除标志，准备收下一帧

        /* 判断帧类型 */
        if (vision_frame.type == VISION_BASIC)           // 单目标基本帧
        {
            /* 直接用这些变量： */
            cx = vision_frame.data.basic.cx;         // 目标中心 X 坐标
#if CTRL_TARGET_FROM_VISION_CY
            target = vision_frame.data.basic.cy;         // Vision-provided X set-point
#else
            target = X_middle;                           // Fixed image-centre set-point
#endif

			int32_t desired_position;
			int32_t move_delta;
			uint32_t pulses_x;

			/*
			 * Every new vision frame treats target as the final point.
			 * The controller combines remaining distance and measured ball
			 * speed, and starts braking before the ball reaches the target.
			 */
			desired_position = BallBalance_Update(
				&balance_x,
				target,
				cx,
				HAL_GetTick()
			);
			Output_x = balance_x.command_pulses;

			/*
			 * 相对位置模式：只发送新目标角度与当前软件位置的差值。
			 * 这样平台不会把每一帧的PID输出重复累加。
			 */
			move_delta = desired_position - current_angle_pulses;
			pulses_x = (uint32_t)((move_delta >= 0)
			           ? move_delta
			           : -move_delta);

			if(move_delta > 0)
			{
				Dir_x = 1;
			}
			else if(move_delta < 0)
			{
				Dir_x = 0;
			}
            /* ---- 你的控制逻辑 ---- */
			
	            /* ===== 发给电机 ===== */
			
			if(pulses_x > 0)
			{
				Emm_V5_Pos_Control(
					&huart2,
					1,
					Dir_x,
					20,
					0,
					pulses_x,
					0,
					0
				);

				current_angle_pulses = desired_position;
//				while(rxFrameFlag == false); rxFrameFlag = false;				
			}

			/*
			 * Print after the motor command and only once every three frames,
			 * reducing serial-output delay inside the control loop.
			 */
			control_debug_divider++;
			if(control_debug_divider >= 3U)
			{
				char buf[160];
				control_debug_divider = 0U;
				sprintf(buf,
				        "%.2f,%.2f,%.2f,%ld,%lu,%d,%.2f,%.2f,%.2f,%u\n",
				        cx,
				        target,
				        Output_x,
				        (long)desired_position,
				        (unsigned long)pulses_x,
				        Dir_x,
				        balance_x.velocity,
				        balance_x.velocity_reference,
				        balance_x.stopping_distance,
				        (unsigned int)balance_x.braking);
				UART_SendStr(buf);
			}
			
			
        }

    }

	  
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static int cnt = 0;
	if (htim == &htim1)//1ms
	{
		Key_Tick();
		cnt ++;
		
		if(cnt >= 10)//10ms
		{
			//pid计算
			cnt = 0;
			/* PID在收到新的视觉帧时计算，避免重复使用旧坐标。 */
			
		}



	}
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
