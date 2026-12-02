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
/* Motor current sense path (schematic):
 *   R1 shunt (4-wire) carries the motor current during the PWM on-phase.
 *   IC3 (MCP6006) differential amplifier, symmetric for both inputs:
 *     input resistors R4 / R5, feedback / reference R6+R7 / R37+R40 (2 x 100k each)
 *   U_adc = I_motor * RSHUNT * GAIN  ->  I_motor = U_adc / (RSHUNT * GAIN)
 */
#define CURR_R1 0.005f            ///< Current shunt [Ohm] (R1).
#define CURR_R_INPUT 10000.0f     ///< Amplifier input resistor [Ohm] (R4, R5).
#define CURR_R_FEEDBACK 200000.0f ///< Amplifier feedback/reference resistor [Ohm] (R6+R7, R37+R40: 2 x 100k).

#define RSHUNT CURR_R1                          ///< Current shunt resistance [Ohm].
#define GAIN (CURR_R_FEEDBACK / CURR_R_INPUT)   ///< Gain of the differential amplifier (= 20).

/* Battery voltage sense path (schematic):
 *   +BATT -- R14 -- R15 --+-- R16 -- GND        divider, filtered by C18, clamped by D3
 *                         |
 *                         +-- IC6 (MCP6006) +IN   non-inverting amplifier,
 *                             OUT -> Batt_Sense   feedback R17 (OUT -> -IN), R18 (-IN -> GND)
 *   U_adc = U_batt / R_DIVIDER * BATTGAIN  ->  U_batt = U_adc * R_DIVIDER / BATTGAIN
 */
#define BATT_R14 10000.0f   ///< Divider upper resistor 1 [Ohm] (R14).
#define BATT_R15 10000.0f   ///< Divider upper resistor 2 [Ohm] (R15).
#define BATT_R16 1000.0f    ///< Divider lower resistor [Ohm] (R16).
#define BATT_R17 100000.0f  ///< Op-amp feedback resistor OUT -> -IN [Ohm] (R17).
#define BATT_R18 100000.0f  ///< Op-amp resistor -IN -> GND [Ohm] (R18).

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
/// ADC trigger (TIM3 CCR1) position relative to the commanded end of the motor
/// pulse [timer ticks, 72 MHz]; positive = before, negative = after the end.
/// The shunt current rises nearly linearly from ~0 during the real on-phase
/// (inductive ramp, the driver switches on 3..4 us late) and the measured
/// signal peaks ~1.4 us after the commanded end (driver switch-off delay),
/// for every duty cycle (measured: maxima at -91..-117 ticks for pwm 4000..8000).
/// -100 ticks samples this peak, so the current loop regulates the peak motor
/// current of each PWM period (peak current mode).
#define ADC_TRIGGER_LEAD_TICKS (-100)
/// Smallest trigger compare value: right after the counter minimum, so there is
/// a trigger edge (current loop, battery measurement) even at duty 0.
#define ADC_TRIGGER_MIN_TICKS 1U
/// PWM periods between two battery/VREFINT conversions (10 at 10 kHz = 1 ms).
#define ANALOG_INJECTED_PERIODS 10U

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

/**
 * @brief Average the current values collected since the last call (status output).
 * Call before reading analogMotorCurrent(), e.g. with every status message.
 */
void analogProcess(void);

/** @brief Battery voltage [V] from the latest injected conversion. */
float analogBatteryVoltage(void);

/** @brief Mean motor current [A] between the last two analogProcess() calls. */
float analogMotorCurrent(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_ANALOG_H_ */
