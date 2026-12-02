/*
 * analog.c
 *
 * @brief Analog measurement chain on ADC1: motor current via regular group +
 *        DMA (synchronous to the PWM), battery voltage and VREFINT via
 *        injected group + interrupt. See analog.h for an overview.
 */

#include "analog.h"
#include "adc.h"

/// Priority of the ADC1 interrupt (below the current loop DMA at 0, above SysTick at 15).
#define ADC_IRQ_PRIORITY 2U

/// Packing of the two injected results into one 32-bit word.
#define INJECTED_BATTERY_SHIFT 0U   ///< Bits 0..15: battery (injected rank 1).
#define INJECTED_VREFINT_SHIFT 16U  ///< Bits 16..31: VREFINT (injected rank 2).
#define INJECTED_RAW_MASK 0xFFFFU

#define MILLIAMPERE_PER_AMPERE 1000.0f

/// DMA target: the CURRENT_SAMPLES_PER_PERIOD current samples of one PWM period.
static uint16_t currentSamples[CURRENT_SAMPLES_PER_PERIOD];

/// Raw results of the last injected sequence, battery and VREFINT packed into
/// one word so the main loop always reads a matching pair (written in the ISR).
static volatile uint32_t _injectedRaw = 0;

/// mA per raw current sample (sum of the samples of one period / count included),
/// updated with every new VREFINT reading (ADC ISR), used in the current ISR.
static volatile float _currentScale = 0.0f;

/// Sum and number of current values since the last analogProcess() (status output).
static volatile float _currentSum = 0.0f;
static volatile uint32_t _currentCount = 0;

/// Trigger lead before the commanded pulse end [timer ticks], negative = after
/// the end. Volatile so it can be changed at runtime (e.g. over SWD) to measure
/// the step response of the current amplifier.
static volatile int32_t _adcTriggerLeadTicks = ADC_TRIGGER_LEAD_TICKS;

static uint8_t injectedDivider = 0; ///< Counts PWM periods up to ANALOG_INJECTED_PERIODS.
static float vrefintVoltage = 0.0f; ///< Calibrated VREFINT [V], set in analogStart().
static float motorCurrent = 0.0f;   ///< Mean motor current [A] for the status output.

/**
 * @brief mA per raw sample sum, from the calibrated VREFINT and its raw reading:
 *        raw -> pin voltage (VREFINT corrected) -> shunt current, averaged over the samples.
 */
static float currentScale(uint32_t vrefintRaw)
{
	return vrefintVoltage / (float)vrefintRaw / (GAIN * RSHUNT) * MILLIAMPERE_PER_AMPERE / (float)CURRENT_SAMPLES_PER_PERIOD;
}

void analogStart(void)
{
	vrefintVoltage = VREF_ADC_CALIBRATED; // factory calibration, never changes
	// Until the first VREFINT reading assume VDDA = 3.3 V (raw VREFINT = VREFINT_CAL)
	_currentScale = currentScale(*VREFINT_CAL_ADDR);

	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED); // self calibration before the first conversion

	// Regular group: current samples, triggered by TIM3, circular DMA. The DMA
	// transfer-complete interrupt (once per PWM period) is handled in
	// DMA1_Channel1_IRQHandler(); the half-transfer interrupt is not needed.
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)currentSamples, CURRENT_SAMPLES_PER_PERIOD);
	__HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT);

	// Injected group: end-of-sequence interrupt, started by analogTriggerInjected()
	LL_ADC_ClearFlag_JEOS(ADC1);
	LL_ADC_EnableIT_JEOS(ADC1);
	HAL_NVIC_SetPriority(ADC1_2_IRQn, ADC_IRQ_PRIORITY, 0);
	HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

void analogTriggerInjected(void)
{
	// Start only if the ADC runs and the previous injected sequence has finished
	if (LL_ADC_IsEnabled(ADC1) && !LL_ADC_INJ_IsConversionOngoing(ADC1))
		LL_ADC_INJ_StartConversion(ADC1);
}

void analogAdcInterrupt(void)
{
	if (LL_ADC_IsActiveFlag_JEOS(ADC1))
	{
		// Store both results in one write -> always a consistent pair
		uint32_t battery = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1);
		uint32_t vrefint = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_2);
		_injectedRaw = (battery << INJECTED_BATTERY_SHIFT) | (vrefint << INJECTED_VREFINT_SHIFT);
		if (vrefint != 0U)
			_currentScale = currentScale(vrefint); // follow VDDA changes
		LL_ADC_ClearFlag_JEOC(ADC1);
		LL_ADC_ClearFlag_JEOS(ADC1);
	}
	// Regular overrun (enabled by HAL_ADC_Start_DMA): data is overwritten by
	// configuration, nothing to recover, only clear the flag
	if (LL_ADC_IsActiveFlag_OVR(ADC1))
		LL_ADC_ClearFlag_OVR(ADC1);
}

float analogCurrentInterrupt(void)
{
	// Mean of the samples at the current peak (end of the real on-phase)
	uint32_t rawSum = 0;
	for (uint32_t index = 0; index < CURRENT_SAMPLES_PER_PERIOD; index++)
		rawSum += currentSamples[index];
	float currentMa = (float)rawSum * _currentScale;

	_currentSum += currentMa;
	_currentCount++;

	// Battery / VREFINT every ANALOG_INJECTED_PERIODS PWM periods, directly after
	// the current samples, so the injected conversion never delays a current sample
	if (++injectedDivider >= ANALOG_INJECTED_PERIODS)
	{
		injectedDivider = 0;
		analogTriggerInjected();
	}
	return currentMa;
}

void analogUpdateTrigger(void)
{
	// Active motor channel = the larger compare value (the inactive one is 0)
	uint32_t pulseEnd = TIM3->CCR3;
	if (TIM3->CCR4 > pulseEnd)
		pulseEnd = TIM3->CCR4;

	// Trigger _adcTriggerLeadTicks before the pulse end, but always inside the
	// counter range so that every period has a trigger edge
	int32_t trigger = (int32_t)pulseEnd - _adcTriggerLeadTicks;
	if (trigger < (int32_t)ADC_TRIGGER_MIN_TICKS)
		trigger = (int32_t)ADC_TRIGGER_MIN_TICKS;
	if (trigger >= (int32_t)TIM3->ARR)
		trigger = (int32_t)TIM3->ARR - 1;
	TIM3->CCR1 = (uint32_t)trigger;
}

void analogProcess(void)
{
	// Take and reset the accumulated current values (short lock against the 10 kHz ISR)
	__disable_irq();
	float sum = _currentSum;
	uint32_t count = _currentCount;
	_currentSum = 0.0f;
	_currentCount = 0;
	__enable_irq();

	if (count > 0U)
		motorCurrent = sum / (float)count / MILLIAMPERE_PER_AMPERE;
}

float analogBatteryVoltage(void)
{
	uint32_t raw = _injectedRaw; // one read: battery and VREFINT from the same sequence
	uint32_t batteryRaw = (raw >> INJECTED_BATTERY_SHIFT) & INJECTED_RAW_MASK;
	uint32_t vrefintRaw = (raw >> INJECTED_VREFINT_SHIFT) & INJECTED_RAW_MASK;
	if (vrefintRaw == 0U)
		return 0.0f; // no injected result yet

	// raw -> pin voltage (VREFINT corrected) -> undo op-amp gain and divider
	return (float)batteryRaw * (vrefintVoltage / (float)vrefintRaw) * (R_DIVIDER / BATTGAIN);
}

float analogMotorCurrent(void)
{
	return motorCurrent;
}
