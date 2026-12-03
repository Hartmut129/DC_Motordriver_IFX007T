/*
 * analog.h
 *
 *  Created on: Aug 12, 2025
 *      Author: Laptop
 *
 * @brief Analog measurement chain on ADC1 (motor current, battery voltage).
 *
 * ADC1 is split into two groups:
 *  - Regular group:  motor current (PA1, ADC1_IN2), CURRENT_SAMPLES_PER_PERIOD
 *                    samples per PWM period, triggered by TIM3 (TRGO = CH1)
 *                    at the current peak (analogUpdateTrigger()),
 *                    written by DMA. The DMA interrupt (10 kHz) calls
 *                    analogCurrentInterrupt(), which returns the motor current
 *                    for the current loop.
 *  - Injected group: battery voltage (PA2, ADC1_IN3) and VREFINT, started by
 *                    software from the current interrupt every
 *                    ANALOG_INJECTED_PERIODS PWM periods (1 ms), directly
 *                    after the current samples, read in the ADC end-of-sequence
 *                    interrupt (analogAdcInterrupt()).
 * All readings are corrected with VREFINT and its factory calibration value,
 * so they do not depend on the actual VDDA.
 */

#ifndef INC_ANALOG_H_
#define INC_ANALOG_H_

#include "main.h"
#include "stm32f3xx_ll_adc.h" // VREFINT_CAL_ADDR, VREFINT_CAL_VREF

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Hardware scaling constants
 * ------------------------------------------------------------------------- */
/* Component values of the current and battery sense paths: see config.h */
/* Motor current: I_motor = U_adc / (RSHUNT * GAIN) */
#define RSHUNT CURR_R1                          ///< Current shunt resistance [Ohm].
#define GAIN (CURR_R_FEEDBACK / CURR_R_INPUT)   ///< Gain of the differential amplifier (= 20).

/* Battery voltage: U_batt = U_adc * R_DIVIDER / BATTGAIN */
/// Divider ratio U_batt / U_divider = (R14 + R15 + R16) / R16 (= 21).
#define R_DIVIDER ((BATT_R14 + BATT_R15 + BATT_R16) / BATT_R16)
/// Gain of the non-inverting op-amp stage = 1 + R17 / R18 (= 2).
#define BATTGAIN (1.0f + BATT_R17 / BATT_R18)

#define ADC_FULL_SCALE 4095.0f  ///< Maximum raw value of the 12 bit ADC.
#define MILLIVOLT_PER_VOLT 1000.0f
/**
 * @brief Actual voltage of the internal reference VREFINT [V] of this chip.
 *
 * Calculated from the factory calibration value VREFINT_CAL (raw VREFINT
 * reading taken by ST at VDDA = VREFINT_CAL_VREF = 3.3 V, stored in system
 * memory): VREFINT = 3.3 V * VREFINT_CAL / 4095 (~1.23 V instead of nominal 1.2 V).
 * Evaluated once in analogStart(); every reading is converted with
 *   U = raw * (VREFINT / raw_vref)
 */
#define VREF_ADC_CALIBRATED (((float)VREFINT_CAL_VREF / MILLIVOLT_PER_VOLT) * (float)(*VREFINT_CAL_ADDR) / ADC_FULL_SCALE)

/// Current samples per PWM period (regular ranks, 2 x 1.1 us at the current peak).
#define CURRENT_SAMPLES_PER_PERIOD 2U
/* ADC trigger position ADC_TRIGGER_LEAD_TICKS: see config.h */
/// Smallest trigger compare value: right after the counter minimum, so there is
/// a trigger edge (current loop, battery measurement) even at duty 0.
#define ADC_TRIGGER_MIN_TICKS 1U
/// Number of injected conversions: battery voltage (rank 1) and VREFINT (rank 2).
#define ANALOG_INJECTED_CHANNELS 2U
/* Battery/VREFINT interval ANALOG_INJECTED_PERIODS: see config.h */

/**
 * @brief Calibrate and start ADC1 (regular group with DMA, injected interrupt).
 * Call once after MX_ADC1_Init(), MX_DMA_Init() and with TIM3 running.
 */
void analogStart(void);

/**
 * @brief Start one injected conversion (battery + VREFINT) if none is running.
 * Called from analogCurrentInterrupt() every ANALOG_INJECTED_PERIODS periods.
 */
void analogTriggerInjected(void);

/**
 * @brief Current interrupt work (DMA transfer complete, once per PWM period):
 *        evaluate the current samples, start the injected group when due.
 * @return Motor current in the on-phase [mA].
 */
float analogCurrentInterrupt(void);

/**
 * @brief Move the ADC trigger (TIM3 CCR1) to ADC_TRIGGER_LEAD_TICKS relative to
 *        the end of the active motor pulse (CCR3/CCR4). Call in the current
 *        interrupt after the new duty has been written; CCR1 and the duty are
 *        both preloaded and take effect at the same update event.
 */
void analogUpdateTrigger(void);

/**
 * @brief ADC1 interrupt work: read the injected results, clear the flags.
 * Called from ADC1_2_IRQHandler().
 */
void analogAdcInterrupt(void);

/** @brief Battery voltage [V] from the latest injected conversion. */
float analogBatteryVoltage(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_ANALOG_H_ */
