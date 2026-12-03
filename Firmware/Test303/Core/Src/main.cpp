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
#include "FastPID.hpp"
#include "BTS7960.hpp"
#include "analog.h"
#include "motor_rpm.h"
#include "commands.hpp"
#include "current_control.hpp"
#include "servo.h"
#include "telemetry.h"
#include "position_control.hpp"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MILLISECONDS_PER_SECOND_F 1000.0f
#define MILLIAMPERE_PER_AMPERE_F 1000.0f
/// Initial speed PID output width; replaced by the current range at startup.
#define PID_INITIAL_OUTPUT_BITS 14
/* Settings (gains, limits, USB timing, ...): see config.h */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* ---- USB communication buffers ---- */
uint8_t RxBuffer[RX_BUFFER_SIZE] = {0}; ///< Incoming command string "key:value;...", 0-terminated.
uint16_t rxLength = 0;		  ///< Bytes in RxBuffer not executed yet (incomplete command).
bool debug = false; ///< Debug mode: all telemetry streams on, motor runs without host keep-alive.

/* ---- Variables shared with interrupts (declared extern in main.h) ---- */
volatile int16_t alive;		 ///< Host keep-alive timer [ms]; reloaded on every received command, decremented in SysTick.
volatile int64_t counter;	 ///< Total A/B encoder counts since start (updated in TIM4 ISR).

/* ---- Speed controller (outer loop) ---- */
float speedPropGain = SPEED_KP_DEFAULT;   ///< Speed PID proportional gain [mA/rpm] (USB "kp").
float speedIntGain = SPEED_KI_DEFAULT;    ///< Speed PID integral gain [mA/(rpm*s)] (USB "ki").
float speedDerivGain = SPEED_KD_DEFAULT;  ///< Speed PID derivative gain [mA*s/rpm] (USB "kd").
/// Speed PID loop rate [Hz] = 1000 / pidPeriodms.
float speedPidRateHz = MILLISECONDS_PER_SECOND_F / (float)SPEED_PID_PERIOD_MIN_MS;
/// Speed controller: setpoint/feedback in RPM, output = current target [mA]; unsigned
/// output (direction is handled separately).
FastPID pid(speedPropGain, speedIntGain, speedDerivGain, speedPidRateHz, PID_INITIAL_OUTPUT_BITS, false);

/* ---- Current controller (inner loop, 10 kHz, current_control.cpp) ---- */
float currentPropGain = CURRENT_KP_DEFAULT; ///< Current PI proportional gain [duty counts per mA] (USB "ckp").
float currentIntGain = CURRENT_KI_DEFAULT;  ///< Current PI integral gain [duty counts per mA*s] (USB "cki").
float currentLimitA = CURRENT_LIMIT_MA / MILLIAMPERE_PER_AMPERE_F; ///< Current limit [A] (USB "imax", max 7 A).
float frictionFfmA = FRICTION_FF_DEFAULT_MA; ///< Friction feed-forward current [mA] at 0 rpm (USB "iff" in A).
uint32_t pidPeriodms = SPEED_PID_PERIOD_MIN_MS; ///< Current PID period [ms], adapted to the speed (motor_rpm.c).
float derivCutoffHz = DERIV_CUTOFF_DEFAULT_HZ; ///< Cutoff [Hz] of the low pass in the PID derivative path (tunable via USB "kdf", 0 = off).
Pin enablePin = {enable_GPIO_Port, enable_Pin}; ///< Common enable (INH) pin of both half-bridges.
int16_t setpoint = 0;						 ///< Speed setpoint [RPM], sign = direction.

/* ---- Motor driver (H-bridge) on TIM3 CH3/CH4 ---- */
Pwm leftPwm = {&htim3, MOTOR_PWM_CHANNEL_3, &TIM3->CCR3};
Pwm rightPwm = {&htim3, MOTOR_PWM_CHANNEL_4, &TIM3->CCR4};

BTS7960 motor(enablePin, enablePin, leftPwm, rightPwm);

/* ---- Encoder / speed measurement ---- */
#ifdef ENCODER_AS5047
as5047p_handle_t as5047p; ///< AS5047P magnetic encoder handle.
#endif
Motordata motordata;	  ///< Speed/distance measurement state (see motor_rpm.h).
extern uint32_t pidtimer; ///< ms counter incremented in SysTick, used to schedule the PID loop.
int32_t currentTargetmA = 0; ///< Last speed PID output = current target [mA] (telemetry "y").

uint32_t lastPollms = 0;   ///< Time stamp [ms] of the last executed command.

/* ---- Command processing ---- */
uint16_t forcedPwm = 0; ///< Open-loop PWM value set via "pwm" command; != 0 bypasses the PID.
int8_t motorDirection = 0; ///< Selected motor channel: 1 = positive (TurnLeft), -1 = negative (TurnRight), 0 = none.

/* ---- Position controller (outermost loop, position_control.cpp) ---- */
bool positionMode = false; ///< Position control active ("pos"): the speed setpoint comes from the position loop.
float positionPropGain = POSITION_KP_DEFAULT;  ///< Position PID proportional gain [rpm/rev] (USB "pkp").
float positionIntGain = POSITION_KI_DEFAULT;   ///< Position PID integral gain [rpm/(rev*s)] (USB "pki").
float positionDerivGain = POSITION_KD_DEFAULT; ///< Position PID derivative gain [rpm*s/rev] (USB "pkd").

uint8_t usbInitError = 1; ///< 1 while the USB virtual COM port is not ready.

/// USB command of every telemetry topic, in TelemetryTopic order.
static const CommandId telemetryCommands[TELEMETRY_TOPIC_COUNT] = {
	CMD_AMP, CMD_VOLT, CMD_RPM, CMD_DIST, CMD_Y, CMD_SETPOINT, CMD_TS, CMD_TP};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/// Friction feed-forward current [mA] for a speed setpoint [rpm].
static float frictionFeedForward(int16_t speedSetpoint);
/// Set the speed PID output range to -feed-forward .. current limit [mA].
static void updateSpeedPidRange(void);
/// Apply the decoded USB commands to motor, controller, servo and telemetry.
static void applyCommands(const CommandSet &commands);
/// Select the motor channel: 1 = positive direction (TurnLeft), -1 = negative (TurnRight).
static void setMotorDirection(int8_t direction);
/// Set the speed setpoint [rpm, sign = direction]; changes the motor channel only on a sign change.
static void setSpeedSetpoint(int16_t newSetpoint);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
	// Independent watchdog (~1.6 s), active in every build. Frozen while the
	// debugger halts the CPU, so debugging does not cause resets. After a hang
	// (e.g. HardFault, motor already switched off there) the board restarts.
	__HAL_DBGMCU_FREEZE_IWDG();
	MX_IWDG_Init();

	/* USER CODE BEGIN 2 */
	pid.setDerivativeFilter(derivCutoffHz); // low pass in the D path
	pid.setOutputRateLimit(PID_OUTPUT_RATE_LIMIT); // ramp the current target, limits current peaks on steps
	updateSpeedPidRange(); // speed PID output = current target -iff..7000 mA (+ feed-forward)
	currentControlInit(currentPropGain, currentIntGain);						// inner current PI (10 kHz)
	positionControlInit(positionPropGain, positionIntGain, positionDerivGain, speedPidRateHz); // outer position loop
	currentControlSetLimit(CURRENT_LIMIT_MA);

	// Initialise the USB virtual COM port. Up to USB_INIT_ATTEMPTS attempts; the LED toggles
	// on every attempt. If all attempts fail, the firmware keeps running
	// without USB communication (usbInitError stays 1).
	int usbAttemptsLeft = USB_INIT_ATTEMPTS;
	while (usbInitError && usbAttemptsLeft > 0)
	{
		HAL_IWDG_Refresh(&hiwdg); // all attempts together take longer than the watchdog timeout
		MX_USB_DEVICE_Init();
		usbInitError = vcp_init();
		HAL_GPIO_TogglePin(led_GPIO_Port, led_Pin);
		usbAttemptsLeft--;
		HAL_Delay(USB_INIT_RETRY_DELAY_MS);
		HAL_IWDG_Refresh(&hiwdg);
	}
	counter = 0;

	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */

	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL); // Incremental encoder in
	// HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);  //Servo pwm


	// Initialise the speed measurement for the selected encoder type (main.h).
	// Argument 2 = period of the TIM4 update interrupt in 72 MHz timer ticks.
	// Period of the TIM4 update interrupt (speed measurement) in 72 MHz timer ticks
	uint32_t speedTimerTicks = (TIM4->PSC + 1) * (TIM4->ARR + 1);
#ifdef ENCODER_AS5047
	as5047p_make_handle(&as5047p_spi_send,
						&as5047p_spi_read,
						&as5047p_spi_select,
						&as5047p_spi_deselect,
						&as5047p_delay,
						&as5047p);

	initMotorRPM(&as5047p, speedTimerTicks, &motordata);
#endif

#ifdef ENCODER_AB
	initMotorRPM(NULL, speedTimerTicks, &motordata);
#endif

	// Telemetry: rates at which the values are calculated (stream rate limit)
	float speedSampleRateHz = (float)SystemCoreClock / (float)speedTimerTicks;
	telemetrySetSourceRate(TELEMETRY_CURRENT, CURRENT_LOOP_HZ);
	telemetrySetSourceRate(TELEMETRY_VOLTAGE, CURRENT_LOOP_HZ / ANALOG_INJECTED_PERIODS);
	telemetrySetSourceRate(TELEMETRY_SPEED, speedSampleRateHz);
	telemetrySetSourceRate(TELEMETRY_DISTANCE, speedSampleRateHz);
	for (uint32_t topic = TELEMETRY_TARGET; topic <= TELEMETRY_PERIOD; topic++)
		telemetrySetSourceRate((TelemetryTopic)topic, speedPidRateHz); // speed PID cycle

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
	//  2. Every COMMAND_POLL_PERIOD_MS: poll USB for commands and execute them
	//  3. Every loop: send the requested telemetry values over USB
	//  4. Every pidPeriodms ms (40..320 ms, adapted to the speed): run the PID speed controller
	//-------------------------------------------------------------------------------------------

	while (1)
	{
		HAL_IWDG_Refresh(&hiwdg); // watchdog: main loop is alive
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
		//-------------------------------------------------------------------------------------------
		// 2. Command reception (every COMMAND_POLL_PERIOD_MS after the last received command).
		//    Format "key:value;..."; supported keys see commands.hpp.
		//-------------------------------------------------------------------------------------------

		if (HAL_GetTick() - lastPollms >= COMMAND_POLL_PERIOD_MS)
		{

			HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, SET);

			// Append new bytes behind the not yet executed rest, never more than
			// the free space (one byte stays free for the terminating 0). Unread
			// bytes stay in the USB FIFO for the next poll.
			int receivedLength = vcp_recv(RxBuffer + rxLength, (uint16_t)(sizeof(RxBuffer) - 1U - rxLength));
			if (receivedLength > 0)
			{
				rxLength += (uint16_t)receivedLength;
				RxBuffer[rxLength] = 0;

				// Execute only complete commands (up to the last ';'), keep the rest,
				// e.g. "speed:10" of "speed:1000;" split over two USB packets
				char *lastSeparator = strrchr((char *)RxBuffer, ';');
				if (lastSeparator != nullptr)
				{
					alive = HOST_KEEPALIVE_MS; // restart the keep-alive timeout
					CommandSet commands;
					if (parseCommands((const char *)RxBuffer, commands) > 0) // decode (commands.cpp)
						applyCommands(commands);								  // execute

					// Move the incomplete rest behind the last ';' to the buffer start
					uint16_t executed = (uint16_t)(lastSeparator - (char *)RxBuffer) + 1U;
					rxLength -= executed;
					memmove(RxBuffer, RxBuffer + executed, rxLength);
					RxBuffer[rxLength] = 0;
					lastPollms = HAL_GetTick();
				}
				else if (rxLength >= sizeof(RxBuffer) - 1U)
				{
					// Full buffer without any ';': no valid command, discard it
					rxLength = 0;
					RxBuffer[0] = 0;
				}
			}
		}

		//-------------------------------------------------------------------------------------------
		// 3. Telemetry output: values requested over USB (one-shot / streams), queued
		//    where they are calculated (interrupts, PID cycle), see telemetry.h
		//-------------------------------------------------------------------------------------------
		if (!usbInitError)
			telemetrySend(vcp_send);

		//-------------------------------------------------------------------------------------------
		// PID loop
		// 4. Speed control, executed every pidPeriodms ms (40 ms nominal, longer at low speed).
		//    Cascade: the speed PID output currentTargetmA is the current target [mA] of the inner
		//    current loop (10 kHz, current_control.cpp), which sets the duty cycle.
		//    The controller works on absolute values (|setpoint|, |rpm|); the
		//    direction is set separately via TurnLeft()/TurnRight().
		//    Priority: forced PWM (current loop off) > current target from the
		//    speed PID (only while host is alive or in debug mode) > stop when
		//    setpoint is 0 > current target 0.
		//-------------------------------------------------------------------------------------------
		if (pidtimer >= pidPeriodms)
		{ // Pid scheduler using Systick
			pidtimer = 0;
			// Position control: the position loop sets the speed setpoint. It works in
			// the encoder frame (positive = position increasing), the polarity maps it
			// to the motor direction.
			if (positionMode && !forcedPwm)
				setSpeedSetpoint((int16_t)lroundf(positionControlStep(getRotations(), (float)getRpm()) * MOTOR_ENCODER_POLARITY));

			if (setpoint && positionMode)
			{
				// Signed feedback: speed in the commanded direction, negative while the
				// motor still turns the other way (overshoot, reversal)
				int32_t commandedDirectionRpm = getRpm() * MOTOR_ENCODER_POLARITY;
				if (setpoint < 0)
					commandedDirectionRpm = -commandedDirectionRpm;
				currentTargetmA = pid.step(abs(setpoint), (int16_t)commandedDirectionRpm);
			}
			else if (setpoint)
				currentTargetmA = pid.step(abs(setpoint), (int16_t)abs(getRpm()));
			else
				currentTargetmA = 0;

			// Adapt speed window and PID period to the current speed (motor_rpm.c).
			// A new period changes the per-sample gains (Ki / rate, Kd * rate), so the
			// gains are reloaded with the new rate.
			uint32_t newPeriodms = adaptSpeedSampling(pidPeriodms, setpoint != 0);
			if (newPeriodms != pidPeriodms)
			{
				pidPeriodms = newPeriodms;
				speedPidRateHz = MILLISECONDS_PER_SECOND_F / (float)pidPeriodms;
				pid.setCoefficients(speedPropGain, speedIntGain, speedDerivGain, speedPidRateHz);
				for (uint32_t topic = TELEMETRY_TARGET; topic <= TELEMETRY_PERIOD; topic++)
					telemetrySetSourceRate((TelemetryTopic)topic, speedPidRateHz);
				positionControlSetRate(speedPidRateHz);
			}
			if (forcedPwm)
			{
				// Open-loop mode: fixed PWM, current loop off, speed PID reset
				currentControlEnable(false);
				motor.Update(forcedPwm);
				pid.clear();
				currentTargetmA = forcedPwm;
			}
			else if (setpoint && (alive > 0 || debug))
			{
				// Closed-loop mode: speed PID output + friction feed-forward = current
				// target of the inner loop
				currentControlSetTarget((float)currentTargetmA + frictionFeedForward(setpoint));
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

			// Controller values on request over USB (stream / one-shot)
			telemetrySample(TELEMETRY_TARGET, (float)currentTargetmA);
			telemetrySample(TELEMETRY_SETPOINT, (float)setpoint);
			telemetrySample(TELEMETRY_WINDOW, (float)getSpeedWindowms());
			telemetrySample(TELEMETRY_PERIOD, (float)pidPeriodms);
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
	return frictionFfmA * (1.0f - speed / FRICTION_FF_FADE_RPM);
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
	int16_t minimummA = -(int16_t)frictionFfmA;
	int16_t maximummA = (int16_t)(currentLimitA * MILLIAMPERE_PER_AMPERE_F);
	if (maximummA <= minimummA)
		maximummA = minimummA + 1; // FastPID needs min < max
	pid.setOutputRange(minimummA, maximummA);
}

/**
 * @brief Apply the decoded USB commands to motor, controller and servo.
 *
 * The commands are applied in this fixed order (independent of their order
 * in the received string): speed, steering, active, brake, PID gains,
 * derivative filter, pwm, debug, current PI gains, current limit, friction feed-forward.
 */
static void applyCommands(const CommandSet &commands)
{
	if (commands.has(CMD_SPEED))
	{
		// Speed control; the sign selects the direction, 0 keeps the current direction
		positionMode = false;
		setSpeedSetpoint((int16_t)commands.get(CMD_SPEED));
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
			// Stop the motor and clear the integrator so it restarts without wind-up.
			// Setpoint and forced PWM are cleared too, otherwise the next PID cycle
			// would drive again; the motor stays braked until a new speed/pwm command.
			currentControlEnable(false);
			motor.Stop();
			pid.clear();
			setpoint = 0;
			forcedPwm = 0;
			positionMode = false;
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
			speedPropGain = commands.get(CMD_KP);
		if (commands.has(CMD_KI))
			speedIntGain = commands.get(CMD_KI);
		if (commands.has(CMD_KD))
			speedDerivGain = commands.get(CMD_KD);
		pid.setCoefficients(speedPropGain, speedIntGain, speedDerivGain, speedPidRateHz);
	}
	if (commands.has(CMD_KDF))
	{
		derivCutoffHz = commands.get(CMD_KDF);
		pid.setDerivativeFilter(derivCutoffHz);
	}
	if (commands.has(CMD_PWM))
	{
		float pwm = commands.get(CMD_PWM);
		// Magnitude = PWM compare value, sign = direction (open loop: current loop off)
		positionMode = false;
		forcedPwm = (uint16_t)fabsf(pwm);
		motor.Enable();
		currentControlEnable(false);
		// Select the channel only on a direction change: selecting sets both
		// channels to 0 (both low sides on), which brakes the running motor hard
		// (short-circuit current) until the next duty is written
		int8_t direction = 1;
		if (pwm < 0)
			direction = -1;
		if (direction != motorDirection)
			setMotorDirection(direction);
		// New duty immediately, not only in the next speed PID cycle (up to 40 ms)
		motor.Update(forcedPwm);
	}
	if (commands.has(CMD_DEBUG))
	{
		// Switching debug on starts all telemetry streams, switching it off stops
		// them; repeated debug:1 (keep-alive) does not reset changed rates
		bool debugRequested = commands.isOn(CMD_DEBUG);
		if (debugRequested && !debug)
			telemetryRequestAll(TELEMETRY_DEBUG_RATE_HZ);
		else if (!debugRequested && debug)
			telemetryRequestAll(TELEMETRY_STOP);
		debug = debugRequested;
	}
	// Current PI gains: update only the received ones, then reload both
	if (commands.has(CMD_CKP) || commands.has(CMD_CKI))
	{
		if (commands.has(CMD_CKP))
			currentPropGain = commands.get(CMD_CKP);
		if (commands.has(CMD_CKI))
			currentIntGain = commands.get(CMD_CKI);
		currentControlSetGains(currentPropGain, currentIntGain);
	}
	if (commands.has(CMD_IMAX))
	{
		// Current limit [A]: limits the current loop and the speed PID output
		float limitmA = commands.get(CMD_IMAX) * MILLIAMPERE_PER_AMPERE_F;
		if (limitmA > CURRENT_LIMIT_MA)
			limitmA = CURRENT_LIMIT_MA;
		else if (!(limitmA > 0.0f)) // also catches NaN
			limitmA = 0.0f;
		currentLimitA = limitmA / MILLIAMPERE_PER_AMPERE_F;
		currentControlSetLimit(limitmA);
		updateSpeedPidRange();
	}
	if (commands.has(CMD_IFF))
	{
		// Friction feed-forward [A], 0 = off; the current loop clamps to the limit
		float feedForwardmA = commands.get(CMD_IFF) * MILLIAMPERE_PER_AMPERE_F;
		if (!(feedForwardmA > 0.0f)) // also catches NaN
			feedForwardmA = 0.0f;
		else if (feedForwardmA > CURRENT_LIMIT_MA)
			feedForwardmA = CURRENT_LIMIT_MA;
		frictionFfmA = feedForwardmA;
		updateSpeedPidRange();
	}
	// Position PID gains: update only the received ones, then reload all at once
	if (commands.has(CMD_PKP) || commands.has(CMD_PKI) || commands.has(CMD_PKD))
	{
		if (commands.has(CMD_PKP))
			positionPropGain = commands.get(CMD_PKP);
		if (commands.has(CMD_PKI))
			positionIntGain = commands.get(CMD_PKI);
		if (commands.has(CMD_PKD))
			positionDerivGain = commands.get(CMD_PKD);
		positionControlSetGains(positionPropGain, positionIntGain, positionDerivGain);
	}
	if (commands.has(CMD_VMAX))
		positionControlSetMaxSpeed(commands.get(CMD_VMAX));
	if (commands.has(CMD_PMIN))
		positionControlSetApproachSpeed(commands.get(CMD_PMIN));
	if (commands.has(CMD_BLEAD))
		positionControlSetBrakeLead(commands.get(CMD_BLEAD));
	if (commands.has(CMD_ACC) || commands.has(CMD_DEC))
	{
		// Ramps: a value of 0 is ignored, so only the received ramp changes
		float accelerationRpmPerS = 0.0f;
		float decelerationRpmPerS = 0.0f;
		if (commands.has(CMD_ACC))
			accelerationRpmPerS = commands.get(CMD_ACC);
		if (commands.has(CMD_DEC))
			decelerationRpmPerS = commands.get(CMD_DEC);
		positionControlSetRamps(accelerationRpmPerS, decelerationRpmPerS);
	}
	// Target position: switches to position control, the ramp starts at the
	// current speed (encoder frame)
	if (commands.has(CMD_POS))
	{
		if (!positionMode)
		{
			positionControlReset((float)getRpm());
			forcedPwm = 0;
			positionMode = true;
		}
		positionControlSetTarget(commands.get(CMD_POS));
	}
	// Telemetry requests: value = rate [Hz], 0 = one-shot, < 0 = stop (telemetry.h)
	for (uint32_t topic = 0; topic < TELEMETRY_TOPIC_COUNT; topic++)
	{
		if (commands.has(telemetryCommands[topic]))
			telemetryRequest((TelemetryTopic)topic, commands.get(telemetryCommands[topic]));
	}
}


/**
 * @brief Select the motor channel for a direction.
 *
 * The current loop is paused so it cannot write the old channel during the
 * change; the next speed PID cycle enables it again.
 *
 * @param direction 1 = positive (TurnLeft), -1 = negative (TurnRight).
 */
static void setMotorDirection(int8_t direction)
{
	currentControlEnable(false);
	if (direction < 0)
		motor.TurnRight();
	else
		motor.TurnLeft();
	motorDirection = direction;
}

/**
 * @brief Set the speed setpoint; switches the motor channel only when the
 *        sign changes (0 keeps the current channel).
 * @param newSetpoint Speed setpoint [rpm], sign = direction.
 */
static void setSpeedSetpoint(int16_t newSetpoint)
{
	if (newSetpoint < 0 && motorDirection != -1)
		setMotorDirection(-1);
	else if (newSetpoint > 0 && motorDirection != 1)
		setMotorDirection(1);
	setpoint = newSetpoint;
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
