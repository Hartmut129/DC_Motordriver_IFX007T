/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "crc.h"
#include "dma.h"
#include "i2c.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "as5047p.h"
#include "stdint.h"
#include <string>
#include "string.h"
#include "usbd_cdc_if.h"
#include "FastPID.h"
#include "BTS7960.h"
#include "analog.h"
#include "motor_rpm.h"
#include "commands.hpp"
#include "current_control.hpp"
#include "servo.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MILLISECONDS_PER_SECOND_F 1000.0f
#define MILLIAMPERE_PER_AMPERE_F 1000.0f
/// Maximum change of the speed PID output (= current target) per second [mA/s]
/// (0 -> 7 A in 0.35 s).
#define PID_OUTPUT_RATE_LIMIT 20000.0f
/// Default friction feed-forward current [mA], added to the current target at low speed.
#define FRICTION_FF_DEFAULT_MA 300.0f
/// Speed setpoint [rpm] at which the friction feed-forward has faded out to 0.
#define FRICTION_FF_FADE_RPM 600.0f
/// Gain scheduling: below this setpoint [rpm] the low-speed gains kpl/kil apply.
#define GAIN_SCHEDULE_LOW_RPM 200.0f
/// Gain scheduling: from this setpoint [rpm] on the normal gains kp/ki apply
/// (linear blend in between).
#define GAIN_SCHEDULE_HIGH_RPM 500.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ---- USB communication buffers ---- */
uint8_t TxBuffer[128] = {0}; ///< Outgoing status message (ASCII).
const uint8_t TxBufferLen = sizeof(TxBuffer);
uint8_t RxBuffer[100] = {0}; ///< Incoming command string "key:value;...".
const uint8_t RxBufferLen = sizeof(RxBuffer);
bool debug = false; ///< Debug mode: extended status output, motor runs without host keep-alive.

/* ---- Variables shared with interrupts (declared extern in main.h) ---- */
volatile int16_t alive;		 ///< Host keep-alive timer [ms]; reloaded on every received command, decremented in SysTick.
volatile int64_t counter;	 ///< Total A/B encoder counts since start (updated in TIM4 ISR).

/* ---- Speed controller (outer loop) ---- */
float kp = 2.0, ki = 10.0, kd = 0.0, hz = 25; ///< Speed PID gains [mA/rpm, mA/(rpm*s), mA*s/rpm] and loop rate [Hz] (USB "kp", "ki", "kd").
int bits = 14;								 ///< Initial PID output width; the range is set to 0..current limit at startup.
bool sign = false;							 ///< Unsigned PID output (direction is handled separately).
FastPID pid(kp, ki, kd, hz, bits, sign);	 ///< Speed controller: setpoint/feedback in RPM, output = current target [mA].

/* ---- Current controller (inner loop, 10 kHz, current_control.cpp) ---- */
float ckp = 0.5f;	///< Current PI proportional gain [duty counts per mA] (USB "ckp").
float cki = 500.0f; ///< Current PI integral gain [duty counts per mA*s] (USB "cki").
float imax = CURRENT_LIMIT_MA / MILLIAMPERE_PER_AMPERE_F; ///< Current limit [A] (USB "imax", max 7 A).
float frictionFfMa = FRICTION_FF_DEFAULT_MA; ///< Friction feed-forward current [mA] at 0 rpm (USB "iff" in A).
float kpLow = 5.0f;  ///< Speed PID kp below GAIN_SCHEDULE_LOW_RPM [mA/rpm] (USB "kpl").
float kiLow = 30.0f; ///< Speed PID ki below GAIN_SCHEDULE_LOW_RPM [mA/(rpm*s)] (USB "kil").
uint32_t pidPeriodMs = SPEED_PID_PERIOD_MIN_MS; ///< Current PID period [ms], adapted to the speed (motor_rpm.c); hz = 1000 / pidPeriodMs.
float kdfc = 5.0;							 ///< Cutoff [Hz] of the low pass in the PID derivative path (tunable via USB "kdf", 0 = off).
Pin enable = {enable_GPIO_Port, enable_Pin}; ///< Common enable (INH) pin of both half-bridges.
int16_t setpoint = 0;						 ///< Speed setpoint [RPM], sign = direction.

/* ---- Motor driver (H-bridge) on TIM3 CH3/CH4 ---- */
// Channel IDs are MOTOR_PWM_CHANNEL_x bit masks (see BTS7960.h), not HAL TIM_CHANNEL_x.
// TIM1 CH1 was used before; replaced by TIM3 CH3 because of a board defect.
// Pwm lpwm = {&htim1 ,MOTOR_PWM_CHANNEL_1, &TIM1->CCR1};
Pwm lpwm = {&htim3, MOTOR_PWM_CHANNEL_3, &TIM3->CCR3};
Pwm rpwm = {&htim3, MOTOR_PWM_CHANNEL_4, &TIM3->CCR4};

BTS7960 motor(enable, enable, lpwm, rpwm);

/* ---- Encoder / speed measurement ---- */
#ifdef ENCODER_AS5047
as5047p_handle_t as5047p; ///< AS5047P magnetic encoder handle.
#endif
Motordata motordata;	  ///< Speed/distance measurement state (see motor_rpm.h).
extern uint32_t pidtimer; ///< ms counter incremented in SysTick, used to schedule the PID loop.
int32_t y = 0;			  ///< Last PID output.

uint32_t timeold = 0, timeold_print = 0; ///< Timestamps [ms] of the last command poll / status print.

/* ---- Command processing ---- */
uint16_t forcepwm = 0; ///< Open-loop PWM value set via "pwm" command; != 0 bypasses the PID.

uint8_t usb_init_error = 1; ///< 1 while the USB virtual COM port is not ready.
int16_t timeout;			///< Remaining USB init retries.
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief Friction feed-forward current for a speed setpoint.
 *
 * Static friction keeps the motor from turning steadily at low speed, the
 * slow speed PID cannot build up the breakaway current in time. A fixed
 * current is added to the current target: full at 0 rpm, fading out linearly
 * to 0 at FRICTION_FF_FADE_RPM (above that the integral part covers friction).
 *
 * @param speedSetpoint Speed setpoint [rpm], sign = direction (0 = no feed-forward).
 * @return Feed-forward current [mA].
 */
static float frictionFeedForward(int16_t speedSetpoint)
{
	if (speedSetpoint == 0)
		return 0.0f;
	float speed = fabsf((float)speedSetpoint);
	if (speed >= FRICTION_FF_FADE_RPM)
		return 0.0f;
	// Linear fade: 1 at 0 rpm, 0 at FRICTION_FF_FADE_RPM
	return frictionFfMa * (1.0f - speed / FRICTION_FF_FADE_RPM);
}

/**
 * @brief Gain scheduling of the speed PID by the speed setpoint.
 *
 * Stick-slip at low speed needs a faster reacting speed loop, but the same
 * gains overshoot at high speed. Below GAIN_SCHEDULE_LOW_RPM the low-speed
 * gains apply, above GAIN_SCHEDULE_HIGH_RPM the normal gains, linear blend in
 * between. Based on the setpoint (not the measured speed), so stick-slip does
 * not toggle the gains. The integrator is kept, the output does not jump.
 *
 * @param speedSetpoint Speed setpoint [rpm], sign = direction.
 */
static void scheduleSpeedGains(int16_t speedSetpoint)
{
	float speed = fabsf((float)speedSetpoint);
	// Blend factor: 0 = low-speed gains, 1 = normal gains
	float blend = (speed - GAIN_SCHEDULE_LOW_RPM) / (GAIN_SCHEDULE_HIGH_RPM - GAIN_SCHEDULE_LOW_RPM);
	if (blend < 0.0f)
		blend = 0.0f;
	if (blend > 1.0f)
		blend = 1.0f;
	float kpScheduled = kpLow + blend * (kp - kpLow);
	float kiScheduled = kiLow + blend * (ki - kiLow);
	pid.setCoefficients(kpScheduled, kiScheduled, kd, hz);
}

/**
 * @brief Set the speed PID output range to -feed-forward .. current limit [mA].
 *
 * The negative part lets the speed PID cancel the friction feed-forward when
 * the motor would run too fast with it (the current loop cannot brake); the
 * sum PID output + feed-forward is clamped to >= 0 by the current loop.
 */
static void updateSpeedPidRange(void)
{
	int16_t minimumMa = -(int16_t)frictionFfMa;
	int16_t maximumMa = (int16_t)(imax * MILLIAMPERE_PER_AMPERE_F);
	if (maximumMa <= minimumMa)
		maximumMa = minimumMa + 1; // FastPID needs min < max
	pid.setOutputRange(minimumMa, maximumMa);
}

/**
 * @brief Apply the decoded USB commands to motor, controller and servo.
 *
 * The commands are applied in this fixed order (independent of their order
 * in the received string): speed, steering, active, brake, PID gains,
 * derivative filter, pwm, debug, current PI gains, current limit, friction feed-forward,
 * low-speed gains.
 */
static void applyCommands(const CommandSet &commands)
{
	if (commands.has(CMD_SPEED))
	{
		float speed = commands.get(CMD_SPEED);
		// Sign selects the direction, 0 keeps the current direction. The current
		// loop is paused so it cannot write the old channel during the change;
		// the next speed PID cycle enables it again.
		if (speed != 0)
			currentControlEnable(false);
		if (speed < 0)
			motor.TurnRight();
		else if (speed > 0)
			motor.TurnLeft();
		setpoint = (int16_t)speed;
	}
	if (commands.has(CMD_STEERING))
	{
		TIM8->CCR1 = servoScale(commands.get(CMD_STEERING));
	}
	if (commands.has(CMD_ACTIVE))
	{
		if (commands.isOn(CMD_ACTIVE))
			motor.Enable();
		else
			motor.Disable();
	}
	if (commands.has(CMD_BRAKE))
	{
		if (commands.isOn(CMD_BRAKE))
		{
			// Stop the motor and clear the integrator so it restarts without wind-up
			currentControlEnable(false);
			motor.Stop();
			pid.clear();
		}
		else
		{
			motor.Enable();
		}
	}
	// PID gains: update only the received ones, then reload all at once
	if (commands.has(CMD_KP) || commands.has(CMD_KI) || commands.has(CMD_KD))
	{
		if (commands.has(CMD_KP))
			kp = commands.get(CMD_KP);
		if (commands.has(CMD_KI))
			ki = commands.get(CMD_KI);
		if (commands.has(CMD_KD))
			kd = commands.get(CMD_KD);
		pid.setCoefficients(kp, ki, kd, hz);
	}
	if (commands.has(CMD_KDF))
	{
		kdfc = commands.get(CMD_KDF);
		pid.setDerivativeFilter(kdfc);
	}
	if (commands.has(CMD_PWM))
	{
		float pwm = commands.get(CMD_PWM);
		// Magnitude = PWM compare value, sign = direction (open loop: current loop off)
		currentControlEnable(false);
		forcepwm = (uint16_t)fabsf(pwm);
		motor.Enable();
		if (pwm < 0)
			motor.TurnRight();
		else
			motor.TurnLeft();
	}
	if (commands.has(CMD_DEBUG))
	{
		debug = commands.isOn(CMD_DEBUG);
	}
	// Current PI gains: update only the received ones, then reload both
	if (commands.has(CMD_CKP) || commands.has(CMD_CKI))
	{
		if (commands.has(CMD_CKP))
			ckp = commands.get(CMD_CKP);
		if (commands.has(CMD_CKI))
			cki = commands.get(CMD_CKI);
		currentControlSetGains(ckp, cki);
	}
	if (commands.has(CMD_IMAX))
	{
		// Current limit [A]: limits the current loop and the speed PID output
		float limitMa = commands.get(CMD_IMAX) * MILLIAMPERE_PER_AMPERE_F;
		if (limitMa > CURRENT_LIMIT_MA)
			limitMa = CURRENT_LIMIT_MA;
		if (!(limitMa > 0.0f))
			limitMa = 0.0f;
		imax = limitMa / MILLIAMPERE_PER_AMPERE_F;
		currentControlSetLimit(limitMa);
		updateSpeedPidRange();
	}
	if (commands.has(CMD_IFF))
	{
		// Friction feed-forward [A], 0 = off; the current loop clamps to the limit
		float feedForwardMa = commands.get(CMD_IFF) * MILLIAMPERE_PER_AMPERE_F;
		if (!(feedForwardMa > 0.0f))
			feedForwardMa = 0.0f;
		if (feedForwardMa > CURRENT_LIMIT_MA)
			feedForwardMa = CURRENT_LIMIT_MA;
		frictionFfMa = feedForwardMa;
		updateSpeedPidRange();
	}
	// Low-speed gains, applied by scheduleSpeedGains() in the next PID cycle
	if (commands.has(CMD_KPL))
		kpLow = commands.get(CMD_KPL);
	if (commands.has(CMD_KIL))
		kiLow = commands.get(CMD_KIL);
}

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
	MX_ADC1_Init();
	MX_CRC_Init();
	MX_SPI1_Init();
	MX_TIM1_Init();
	//MX_TIM2_Init();
	MX_TIM3_Init();
	MX_TIM4_Init();
	MX_TIM6_Init();
	MX_I2C1_Init();

	// MX_TIM8_Init();  // Servo PWM
#ifdef RELEASE
	MX_IWDG_Init();
#endif

	/* USER CODE BEGIN 2 */
	pid.setDerivativeFilter(kdfc); // low pass in the D path (fc = kdfc Hz)
	pid.setOutputRateLimit(PID_OUTPUT_RATE_LIMIT); // ramp the current target, limits current peaks on steps
	updateSpeedPidRange(); // speed PID output = current target -iff..7000 mA (+ feed-forward)
	currentControlInit(ckp, cki);						// inner current PI (10 kHz)
	currentControlSetLimit(CURRENT_LIMIT_MA);

	// Initialise the USB virtual COM port. Up to 5 attempts; the LED toggles
	// on every attempt. If all attempts fail, the firmware keeps running
	// without USB communication (usb_init_error stays 1).
	timeout = 5;
	while (usb_init_error && timeout)
	{
		MX_USB_DEVICE_Init();
		usb_init_error = vcp_init();
		HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);
		timeout--;
		HAL_Delay(750);
	}
	counter = 0;

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */

	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL); // Incremental encoder in
	// HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);  //Servo pwm


	// Initialise the speed measurement for the selected encoder type (main.h).
	// Argument 2 = period of the TIM4 update interrupt in 72 MHz timer ticks.
#ifdef ENCODER_AS5047
	as5047p_make_handle(&as5047p_spi_send,
						&as5047p_spi_read,
						&as5047p_spi_select,
						&as5047p_spi_deselect,
						&as5047p_delay,
						&as5047p);

	initMotorRPM(&as5047p, (TIM4->PSC + 1) * (TIM4->ARR + 1), &motordata);
#endif

#ifdef ENCODER_AB
	initMotorRPM(NULL, (TIM4->PSC + 1) * (TIM4->ARR + 1), &motordata);
#endif

	// TIM3 runs permanently: motor PWM (CH3/CH4, centre-aligned 10 kHz) and the
	// ADC trigger (CH1 -> TRGO) for the current measurement, also with the motor off
	__HAL_TIM_ENABLE(&htim3);

	// ADC1: motor current (regular group, TIM3 triggered, DMA -> current loop) and
	// battery voltage + VREFINT (injected group, every 1 ms), see analog.c
	analogStart();

	// Start TIM4 update interrupt -> periodic speed measurement (stm32f3xx_it.c)
	HAL_TIM_Base_Start_IT(&htim4);

	// TIM8->CCR1 = SERVONEUTRAL;

	//-------------------------------------------------------------------------------------------
	// Main loop (cooperative scheduling, no RTOS):
	//  (current measurement and current loop run in the DMA interrupt, 10 kHz)
	//  2. Every 75 ms: poll USB for commands and execute them
	//  3. Every 50 ms: send status message over USB
	//  4. Every pidPeriodMs ms (40..320 ms, adapted to the speed): run the PID speed controller
	//-------------------------------------------------------------------------------------------

	while (1)
	{
#ifdef RELEASE
		HAL_IWDG_Refresh(&hiwdg);
#endif
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
		//-------------------------------------------------------------------------------------------
		// 2. Command reception (every 75 ms after the last received command).
		//    Format "key:value;..."; supported keys see commands.hpp.
		//-------------------------------------------------------------------------------------------

		if (HAL_GetTick() - timeold >= 75)
		{

			HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, SET);

			memset(RxBuffer, 0, sizeof(RxBuffer));
			memset(TxBuffer, 0, sizeof(TxBuffer));

			// Note: RxBuffer only holds 100 bytes, but up to 255 bytes are requested.
			int len = vcp_recv(RxBuffer, 255); // Read up to 255 bytes
			if (len > 1)					   // If some data was read, do something
			{
				alive = 1000; // ms to timeout
				CommandSet commands;
				if (parseCommands((const char *)RxBuffer, commands) > 0) // decode (commands.cpp)
					applyCommands(commands);								  // execute

				timeold = HAL_GetTick();
			}
		}

		//-------------------------------------------------------------------------------------------
		// 3. Status output every 50 ms:
		//    "dist:<rev>,speed:<rpm>,volt:<V>,amp:<A>"  (debug mode: + current target y [mA],
		//    setpoint, speed window ts [ms] and PID period tp [ms])
		//    amp = mean on-phase motor current since the last message.
		//-------------------------------------------------------------------------------------------
		if (HAL_GetTick() - timeold_print >= 50)
		{
			analogProcess(); // average of the current samples of the last 50 ms
			if (debug)
				snprintf((char *)TxBuffer, sizeof(TxBuffer),
						"DEBUG dist:%.3f,speed:%.3f,volt:%.3f,amp:%.3f,y:%li,setpoint:%i,ts:%lu,tp:%lu\n\r",
						getRotations(), (float)getRpm(), analogBatteryVoltage(), analogMotorCurrent(), y,
						setpoint, getSpeedWindowMs(), pidPeriodMs);
			else
				snprintf((char *)TxBuffer, sizeof(TxBuffer),
						"dist:%.3f,speed:%.3f,volt:%.3f,amp:%.3f\n\r",
						getRotations(), (float)getRpm(), analogBatteryVoltage(), analogMotorCurrent());
			if (!usb_init_error)
				vcp_send(TxBuffer, strlen((const char *)TxBuffer));

			timeold_print = HAL_GetTick();
		}

		//-------------------------------------------------------------------------------------------
		// PID loop
		// 4. Speed control, executed every pidPeriodMs ms (40 ms nominal, longer at low speed).
		//    Cascade: the speed PID output y is the current target [mA] of the inner
		//    current loop (10 kHz, current_control.cpp), which sets the duty cycle.
		//    The controller works on absolute values (|setpoint|, |rpm|); the
		//    direction is set separately via TurnLeft()/TurnRight().
		//    Priority: forced PWM (current loop off) > current target from the
		//    speed PID (only while host is alive or in debug mode) > stop when
		//    setpoint is 0 > current target 0.
		//-------------------------------------------------------------------------------------------
		if (pidtimer >= pidPeriodMs)
		{ // Pid scheduler using Systick
			pidtimer = 0;
			scheduleSpeedGains(setpoint); // gains for this setpoint (low / blend / normal)
			if (setpoint)
				y = pid.step(abs(setpoint), (int16_t)abs(getRpm()));
			else
				y = 0;

			// Adapt speed window and PID period to the current speed (motor_rpm.c).
			// A new period changes the per-sample gains (Ki/hz, Kd*hz); they are
			// reloaded with the new hz by scheduleSpeedGains() in the next cycle.
			uint32_t newPeriodMs = adaptSpeedSampling(pidPeriodMs, setpoint != 0);
			if (newPeriodMs != pidPeriodMs)
			{
				pidPeriodMs = newPeriodMs;
				hz = MILLISECONDS_PER_SECOND_F / (float)pidPeriodMs;
			}
			if (forcepwm)
			{
				// Open-loop mode: fixed PWM, current loop off, speed PID reset
				currentControlEnable(false);
				motor.Update(forcepwm);
				pid.clear();
				y = forcepwm;
			}
			else if (setpoint && (alive > 0 || debug))
			{
				// Closed-loop mode: speed PID output + friction feed-forward = current
				// target of the inner loop
				currentControlSetTarget((float)y + frictionFeedForward(setpoint));
				currentControlEnable(true);
			}
			else if (!setpoint)
			{
				currentControlEnable(false);
				motor.Stop();
				pid.clear();
			}
			else
			{
				// Host keep-alive lost: no driving current (motor coasts)
				currentControlSetTarget(0.0f);
			}
		}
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
	RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_ON;
	RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
	{
		Error_Handler();
	}
	PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_TIM1 | RCC_PERIPHCLK_TIM8 | RCC_PERIPHCLK_ADC12;
	PeriphClkInit.Adc12ClockSelection = RCC_ADC12PLLCLK_DIV4;
	PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
	PeriphClkInit.USBClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
	PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
	PeriphClkInit.Tim8ClockSelection = RCC_TIM8CLK_HCLK;
	if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
	{
		Error_Handler();
	}

	/** Enables the Clock Security System
	 */
	HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */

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
