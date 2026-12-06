/*
 * PIDThread.cpp
 *
 *  Created on: 29 May 2020
 *      Author: Ralim
 */

#include "BSP.h"
#include "FreeRTOS.h"
#include "Settings.h"
#include "TipThermoModel.h"
#include "cmsis_os.h"
#include "configuration.h"
#include "history.hpp"
#include "main.hpp"
#include "power.hpp"
#include "task.h"

#ifndef PID_MAX_SETPOINT_C
#define PID_MAX_SETPOINT_C 450
#endif

#ifdef POW_PD
#if POW_PD == 1
#include "USBPD.h"
#endif
#endif

TaskHandle_t               pidTaskNotification         = NULL;
volatile TemperatureType_t currentTempTargetDegC       = 0; // Current temperature target in C
volatile int32_t           powerSupplyWattageLimit     = 0;
volatile uint8_t           heaterThermalRunawayCounter = 0;

static volatile TickType_t heaterCommandUpdated;
static volatile HeaterFault heaterFault;
static volatile uint16_t heaterFaultADC;

void setHeaterTarget(TemperatureType_t targetDegC) {
  taskENTER_CRITICAL();
  if (targetDegC == 0 && currentTempTargetDegC != 0) {
    setTipPWM(0, false);
  }
  currentTempTargetDegC = targetDegC;
  heaterCommandUpdated = xTaskGetTickCount();
  taskEXIT_CRITICAL();
}

HeaterFault getHeaterFault() { return heaterFault; }
uint16_t getHeaterFaultADC() { return heaterFaultADC; }

void acknowledgeHeaterFault() {
  taskENTER_CRITICAL();
  heaterFault = HeaterFault::None;
  heaterThermalRunawayCounter = 0;
  taskEXIT_CRITICAL();
}

#ifdef MODEL_S20
#include "HUB238.hpp"

static bool haveHeated;
static uint16_t pendingOvertempADC;
static unsigned startupEnergyMilliJoules;
static uint16_t startupTip;
static TickType_t lastRise;
static uint16_t riseReference;

static bool s20CanHeat(TemperatureType_t target, uint16_t tip, int16_t handle, uint16_t vinX10) {
  if (target <= 0) {
    haveHeated = false;
    pendingOvertempADC = 0;
    startupEnergyMilliJoules = 0;
    startupTip = tip;
  } else if (heaterFault == HeaterFault::None) {
    const int safetyTemperature = handle / 10 +
        (static_cast<int>(tip) - S20_COLD_TIP_ADC) * S20_TIP_DELTA_C_NUMERATOR / S20_TIP_DELTA_C_DENOMINATOR;
    if (tip < S20_TIP_MIN_ADC || tip >= S20_TIP_OPEN_ADC) {
      heaterFault = HeaterFault::TipSensor;
    } else if (handle < 0 || handle >= S20_HANDLE_CUTOFF_X10) {
      heaterFault = HeaterFault::HandleSensor;
    } else if (vinX10 > USB_PD_VMAX * 10 + 5) {
      heaterFault = HeaterFault::InputOvervoltage;
    } else if (safetyTemperature >= MAX_TEMP_C + S20_TIP_OVERTEMP_MARGIN_C) {
      // Skip this pulse immediately; latch only if the next off sample confirms the trip.
      if (pendingOvertempADC) {
        heaterFaultADC = tip > pendingOvertempADC ? tip : pendingOvertempADC;
        heaterFault = HeaterFault::TipOvertemperature;
      }
      pendingOvertempADC = tip;
    } else {
      pendingOvertempADC = 0;
      const uint16_t pdVoltage = hub238_source_voltage();
      const int voltageDifference = vinX10 - pdVoltage * 10;
      if (vinX10 >= 45 && pdVoltage <= USB_PD_VMAX &&
          (pdVoltage ? voltageDifference >= -8 && voltageDifference <= 8 : vinX10 <= 55)) {
        return true;
      }
    }
  }
  lastRise = xTaskGetTickCount();
  riseReference = tip;
  if (heaterFault != HeaterFault::None) {
    heaterThermalRunawayCounter = 255;
  }
  return false;
}

static bool s20CheckHeatingProgress(TemperatureType_t error, uint16_t tip, int32_t x10Watts) {
  if (startupEnergyMilliJoules != UINT32_MAX) {
    if (error <= 10 || !haveHeated) {
      startupEnergyMilliJoules = 0;
      startupTip = tip;
    } else if (tip >= startupTip + 8) {
      startupEnergyMilliJoules = UINT32_MAX;
    } else if (tip < startupTip) {
      startupTip = tip;
    }
  }
  const TickType_t now = xTaskGetTickCount();
  const bool startupFailed = startupEnergyMilliJoules != UINT32_MAX &&
                             startupEnergyMilliJoules >= S20_MINIMUM_RISE_ENERGY_MJ;
  const bool sustainedDemand = error > 15 && x10Watts > 0 && x10Watts >= getX10WattageLimits() / 2;
  if (!sustainedDemand || tip >= riseReference + 8) {
    lastRise = now;
    riseReference = tip;
  }
  if (startupFailed || (sustainedDemand && now - lastRise >= THERMAL_RUNAWAY_TIME_SEC * TICKS_SECOND)) {
    heaterFault = HeaterFault::NoTemperatureRise;
    heaterThermalRunawayCounter = 255;
    return false;
  }
  return true;
}

#endif

#ifndef NO_KEEP_AWAKE_PULSE
static TickType_t powerPulseWaitUnit     = 25 * TICKS_100MS;
static TickType_t powerPulseDurationUnit = (5 * TICKS_100MS) / 2;
#endif

static int32_t getPIDResultX10Watts(TemperatureType_t set_point, TemperatureType_t current_value);
static void    detectThermalRunaway(const TemperatureType_t currentTipTempInC, const uint32_t x10WattsOut);
static void    setOutputx10WattsViaFilters(int32_t x10Watts);
int32_t        getX10WattageLimits();

/* StartPIDTask function */
void startPIDTask(void const *argument __unused) {
  /*
   * We take the current tip temperature & evaluate the next step for the tip
   * control PWM.
   */
  setTipX10Watts(0); // disable the output at startup

  setHeaterTarget(0);

  pidTaskNotification = xTaskGetCurrentTaskHandle();

  TemperatureType_t PIDTempTarget = 0;
  // Pre-seed the adc filters
  for (int i = 0; i < 32; i++) {
    ulTaskNotifyTake(pdTRUE, 5);
    TipThermoModel::getTipInC(true);
    getInputVoltageX10(getSettingValue(SettingsOptions::VoltageDiv), 1);
  }

  while (preStartChecks() == 0) {
    resetWatchdog();
    ulTaskNotifyTake(pdTRUE, 2000);
  }
// Wait for PD if its in the middle of negotiation
#ifdef POW_PD
#if POW_PD == 1
  // This is an FUSB based PD capable device
  // Wait up to 3 seconds for USB-PD to settle
  while (USBPowerDelivery::negotiationInProgress() && xTaskGetTickCount() < (TICKS_SECOND * 3)) {
    resetWatchdog();
    ulTaskNotifyTake(pdTRUE, TICKS_100MS);
  }
#endif
#endif

#ifdef MCU_TEMP_CUTOFF_C
  // Reference the die temperature sensor to the handle NTC now that the ADC has samples (cold boot: same temperature)
  calibrateMCUTemperature(getHandleTemperature(0) / 10);
#endif

  int32_t    x10WattsOut             = 0;
  TickType_t lastThermalRunawayDecay = xTaskGetTickCount();

  for (;;) {
    x10WattsOut = 0;
    // This is a call to block this thread until the ADC does its samples
    if (ulTaskNotifyTake(pdTRUE, TICKS_SECOND * 2)) {
      // Do the reading here to keep the temp calculations churning along
      TemperatureType_t currentTipTempInC = TipThermoModel::getTipInC(true);

      PIDTempTarget = currentTempTargetDegC;
      if (xTaskGetTickCount() - heaterCommandUpdated >= 2 * TICKS_SECOND) {
#ifdef MODEL_S20
        if (PIDTempTarget > 0 && heaterFault == HeaterFault::None) {
          heaterFault = HeaterFault::CommandTimeout;
          heaterThermalRunawayCounter = 255;
        }
#endif
#ifdef TIP_PID_RESET_WHEN_OFF
        getPIDResultX10Watts(0, 0);
#endif
        setTipX10Watts(0);
        resetWatchdog();
        continue;
      }
#ifdef MODEL_S20
      const uint16_t tip = getTipRawTemp(0) / S20_ADC_OVERSAMPLE_SCALE;
      const uint16_t vinX10 = getInputVoltageX10(0, 0);
      if (!s20CanHeat(PIDTempTarget, tip, getHandleTemperature(0), vinX10)) {
        PIDTempTarget = 0;
      }
#endif
#ifdef POW_DC
      // Never drive the tip below the DC minimum input voltage (9 V, or the battery cell cut-off). The soldering
      // mode exits on undervoltage as well, but only after its 2 s ADC settling delay; a 5 V USB host port would
      // already have been overloaded and dropped VBUS by then.
      if (PIDTempTarget > 0 && getIsPoweredByDCIN() && getInputVoltageX10(getSettingValue(SettingsOptions::VoltageDiv), 0) < lookupVoltageLevel()) {
        PIDTempTarget = 0;
      }
#endif
#ifdef MCU_TEMP_CUTOFF_C
      // Last line of defence for the output stage: if the MCU die gets this hot, stop heating and raise the
      // thermal runaway warning (the handle NTC derate should have kicked in long before this)
      if (getMCUTemperatureC() > MCU_TEMP_CUTOFF_C) {
        PIDTempTarget               = 0;
        heaterThermalRunawayCounter = 255;
      }
#endif
      if (PIDTempTarget > 0) {
        if (PIDTempTarget > PID_MAX_SETPOINT_C) {
          PIDTempTarget = PID_MAX_SETPOINT_C;
        }
        // Safety check that not aiming higher than current tip can measure
        if (PIDTempTarget > TipThermoModel::getTipMaxInC()) {
          PIDTempTarget = TipThermoModel::getTipMaxInC();
        }

        x10WattsOut = getPIDResultX10Watts(PIDTempTarget, currentTipTempInC);
#ifdef MODEL_S20
        if (currentTipTempInC > PIDTempTarget + 3 || !s20CheckHeatingProgress(PIDTempTarget - currentTipTempInC, tip, x10WattsOut)) {
          x10WattsOut = 0;
        }
#endif
        detectThermalRunaway(currentTipTempInC, x10WattsOut);
      } else {
#ifdef TIP_PID_RESET_WHEN_OFF
        getPIDResultX10Watts(0, 0);
#endif
        detectThermalRunaway(currentTipTempInC, 0);
      }
      setOutputx10WattsViaFilters(x10WattsOut);
#ifdef MODEL_S20
      if (const uint8_t pulseMs = getHeaterPulseMilliseconds()) {
        haveHeated = true;
        if (PIDTempTarget - currentTipTempInC > 10 && startupEnergyMilliJoules != UINT32_MAX) {
          startupEnergyMilliJoules += pulseMs * vinX10 * vinX10 / (TIP_RESISTANCE * 10);
        }
      } else if (x10WattsOut && heaterThermalRunawayCounter <= 8 &&
                 X10WattsToPWM(x10WattsOut, 0) * S20_MAX_PULSE_MS >= powerPWM) {
        heaterFault = HeaterFault::HeaterTimer;
        heaterThermalRunawayCounter = 255;
        setTipPWM(0, false);
      }
#endif
    } else {
      // ADC interrupt timeout
      setTipPWM(0, false);
    }
#ifdef DEBUG_UART_OUTPUT
    log_system_state(x10WattsOut);
#endif
    if (xTaskGetTickCount() - lastThermalRunawayDecay > TICKS_SECOND) {
      lastThermalRunawayDecay = xTaskGetTickCount();
      if (heaterThermalRunawayCounter > 0) {
        heaterThermalRunawayCounter--;
      }
    }
  }
}

#ifdef TIP_CONTROL_PID
#ifndef TIP_PID_INTEGRAL_LIMIT_SCALE
#define TIP_PID_INTEGRAL_LIMIT_SCALE 5 // The I term may contribute up to this many percent of the max output
#endif
template <class T, T Kp, T Ki, T Kd, T integral_limit_scale> struct PID {
  T previous_error_term;
  T integration_running_sum;

  T update(const T set_point, const T new_reading, const TickType_t interval_ms, const T max_output) {
    const T target_delta = set_point - new_reading;

    // Proportional term
    const T kp_result = Kp * target_delta;

    // Integral term as we use mixed sampling rates, we cant assume a constant sample interval
    // Thus we multiply this out by the interval time to ~= dv/dt
    // Then the shift by 1000 is ms -> Seconds

#ifdef TIP_PID_INTEGRAL_RESET_C
    // Clear the integral when the error is large, to prevent windup during heat-up
    if (target_delta > TIP_PID_INTEGRAL_RESET_C || target_delta < -TIP_PID_INTEGRAL_RESET_C) {
      integration_running_sum = 0;
    } else
#endif
    {
#ifdef TIP_PID_ANTI_WINDUP
      if (target_delta < 0 || kp_result + integration_running_sum / 100 < max_output)
#endif
      {
        integration_running_sum += (target_delta * (T)interval_ms * Ki) / 1000;
      }
    }

    // We constrain integration_running_sum to limit windup
    // This is not overly required for most use cases but can prevent large overshoot in constrained implementations
    if (integration_running_sum > integral_limit_scale * max_output) {
      integration_running_sum = integral_limit_scale * max_output;
#ifdef TIP_PID_ANTI_WINDUP
    } else if (integration_running_sum < 0) {
      integration_running_sum = 0;
#else
    } else if (integration_running_sum < -integral_limit_scale * max_output) {
      integration_running_sum = -integral_limit_scale * max_output;
#endif
    }
    // Calculate the integral term, we use a shift 100 to get precision in integral as we often need small amounts
    T ki_result = integration_running_sum / 100;

    // Derivative term
    T derivative = (target_delta - previous_error_term);
    T kd_result  = ((Kd * derivative) / (T)(interval_ms));

    // Summation of the outputs
    T output = kp_result + ki_result + kd_result;

    // Restrict to max / 0
    if (output > max_output) {
      output = max_output;
    } else if (output < 0) {
      output = 0;
    }

    // Save target_delta to previous target_delta
    previous_error_term = target_delta;

    return output;
  }
};
#else
template <class T = TemperatureType_t> struct Integrator {
  T sum;

  T update(const T val, const int32_t inertia, const int32_t gain, const int32_t rate, const int32_t limit) {
    // Decay the old value. This is a simplified formula that still works with decent results
    // Ideally we would have used an exponential decay but the computational effort required
    // by exp function is just not justified here in respect to the outcome
    sum = (sum * (100 - (inertia / rate))) / 100;
    // Add the new value x integration interval ( 1 / rate)
    sum += (gain * val) / rate;

    // constrain the output between +- our max power output, this limits windup when doing the inital heatup or when solding something large
    if (sum > limit) {
      sum = limit;
    } else if (sum < -limit) {
      sum = -limit;
    }

    return sum;
  }

  void set(T const val) { sum = val; }

  T get(bool positiveOnly = true) const { return (positiveOnly) ? ((sum > 0) ? sum : 0) : sum; }
};
#endif
int32_t getPIDResultX10Watts(TemperatureType_t set_point, TemperatureType_t current_reading) {
  static TickType_t lastCall = 0;

#ifdef TIP_CONTROL_PID
  static PID<TemperatureType_t, TIP_PID_KP, TIP_PID_KI, TIP_PID_KD, TIP_PID_INTEGRAL_LIMIT_SCALE> pid = {0, 0};
#ifdef TIP_PID_LOW_TEMP_C
  // Lower gains below TIP_PID_LOW_TEMP_C, for tips that oscillate at low temperatures with the full gains
  static PID<TemperatureType_t, TIP_PID_LOW_KP, TIP_PID_LOW_KI, TIP_PID_KD, TIP_PID_INTEGRAL_LIMIT_SCALE> pidLow = {0, 0};
#endif

#ifdef TIP_PID_RESET_WHEN_OFF
  if (set_point == 0) {
    pid = {};
    lastCall = 0;
    return 0;
  }
  const TickType_t interval = lastCall == 0 ? S20_HEAT_PERIOD_MS : xTaskGetTickCount() - lastCall;
#else
  const TickType_t interval = xTaskGetTickCount() - lastCall;
#endif

#else
  static Integrator<TemperatureType_t> powerStore = {0};
  const TickType_t                     rate       = TICKS_SECOND / (xTaskGetTickCount() - lastCall);
#endif
  lastCall = xTaskGetTickCount();
  // Sandman note:
  // PID Challenge - we have a small thermal mass that we to want heat up as fast as possible but we don't
  // want to overshot excessively (if at all) the set point temperature. In the same time we have 'imprecise'
  // instant temperature measurements. The nature of temperature reading imprecision is not necessarily
  // related to the sensor (thermocouple) or DAQ system, that otherwise are fairly decent. The real issue	is
  // the thermal inertia. We basically read the temperature in the window between two heating sessions when
  // the output is off. However, the heater temperature does not dissipate instantly into the tip mass so
  // at any moment right after heating, the thermocouple would sense a temperature significantly higher than
  // moments later. We could use longer delays but that would slow the PID loop and that would lead to other
  // negative side effects. As a result, we can only rely on the I term but with a twist. Instead of a simple
  // integrator we are going to use a self decaying integrator that acts more like a dual I term / P term
  // rather than a plain I term. Depending on the circumstances, like when the delta temperature is large,
  // it acts more like a P term whereas on closing to set point it acts increasingly closer to a plain I term.
  // So in a sense, we have a bit of both.
  //																		 So there we go...

  // P = (Thermal Mass) x (Delta Temperature ) / 1sec, where thermal mass is in X10 J / °C and
  // delta temperature is in °C. The result is the power in X10 W needed to raise (or decrease!) the
  // tip temperature with (Delta Temperature ) °C in 1 second.
  // Note on powerStore. On update, if the value is provided in X10 (W) units then inertia shall be provided
  // in X10 (J / °C) units as well.

#ifdef TIP_CONTROL_PID
#ifdef TIP_PID_LOW_TEMP_C
  // Only one controller is in use; clear the integral of the other so it starts at zero after a switch
  if (set_point < TIP_PID_LOW_TEMP_C) {
    pid.integration_running_sum = 0;
    return pidLow.update(set_point, current_reading, interval, getX10WattageLimits());
  }
  pidLow.integration_running_sum = 0;
#endif
  return pid.update(set_point, current_reading, interval, getX10WattageLimits());
#else
  return powerStore.update(((TemperatureType_t)getTipThermalMass()) * (set_point - current_reading), // the required power
                           getTipInertia(),                                                          // Inertia, smaller numbers increase dominance of the previous value
                           2,                                                                        // gain
                           rate,                                                                     // PID cycle frequency
                           getX10WattageLimits());
#endif
}

/*
 * Detection of thermal runaway
 * The goal of this is to handle cases where something has gone wrong
 * 1. The tip MOSFET is broken, so power is being constantly applied to the tip
 * a. This can show as temp being stuck at max
 * b. Or temp rising when the heater is off
 * 2. Broken temperature sense
 * a. Temp is stuck at a value
 * These boil down to either a constantly rising temperature or a temperature that is stuck at a value
 * These are both covered; but looking at the eye/delta between min and max temp seen
 */
void detectThermalRunaway(const TemperatureType_t currentTipTempInC, const uint32_t x10WattsOut) {

  static TemperatureType_t tiptempMin         = 0xFFFF; // Min tip temp seen
  static TemperatureType_t tipTempMax         = 0;      // Max tip temp seen while heater is on
  bool                     thisCycleIsHeating = x10WattsOut > 0;
  static TickType_t        heatCycleStart     = 0;

  static bool haveSeenDelta = false;

#ifdef MODEL_S20
  if (currentTipTempInC == TipThermoModel::InvalidTemperature || !thisCycleIsHeating) {
    tiptempMin = 0xFFFF;
    tipTempMax = 0;
    heatCycleStart = 0;
    haveSeenDelta = false;
    return;
  }
#endif
  // Check for readings being pegged at the top of the ADC while the heater is off
  if (!thisCycleIsHeating && (getTipRawTemp(0) > (ADC_MAX_READING - 8)) && heaterThermalRunawayCounter < 255) {
    heaterThermalRunawayCounter++;
  }

  if (haveSeenDelta) {
    return;
  }

  if (currentTipTempInC < tiptempMin) {
    tiptempMin = currentTipTempInC;
  }
  if (thisCycleIsHeating && currentTipTempInC > tipTempMax) {
    tipTempMax = currentTipTempInC;
  }
  if (thisCycleIsHeating) {
    if (heatCycleStart == 0) {
      heatCycleStart = xTaskGetTickCount();
    }
  } else {
    heatCycleStart = 0;
  }

  if ((xTaskGetTickCount() - heatCycleStart) > (THERMAL_RUNAWAY_TIME_SEC * TICKS_SECOND)) {
    if (tipTempMax > tiptempMin) {
      // Have been heating for min seconds, check if the delta is large enough
      TemperatureType_t delta = tipTempMax - tiptempMin;
      haveSeenDelta           = true;

      if (delta < THERMAL_RUNAWAY_TEMP_C && heaterThermalRunawayCounter < 255) {
        heaterThermalRunawayCounter++;
      }
    }
  }
}

int32_t getX10WattageLimits() {
  int32_t limit = availableW10(0);
  if (getSettingValue(SettingsOptions::PowerLimit) && limit > (getSettingValue(SettingsOptions::PowerLimit) * 10)) {
    limit = getSettingValue(SettingsOptions::PowerLimit) * 10;
  }
  const int32_t supplyLimit = powerSupplyWattageLimit;
  if (supplyLimit && limit > supplyLimit) {
    limit = supplyLimit;
  }
#ifdef ENFORCE_HARDWARE_MAX_WATTAGE
  // Never exceed what the output stage is rated for, even on DC input where there is no supply limit
  if (limit > HARDWARE_MAX_WATTAGE_X10) {
    limit = HARDWARE_MAX_WATTAGE_X10;
  }
#endif
#ifdef HANDLE_DERATE_START_C
  // Derate the output when the handle is getting hot; the MOSFET shares the handle with the NTC.
  // Linear ramp from 100% at HANDLE_DERATE_START_C down to HANDLE_DERATE_MIN_PERCENT at HANDLE_DERATE_END_C.
  {
    const int32_t handleC = getHandleTemperature(0) / 10;
    if (handleC > HANDLE_DERATE_START_C) {
      int32_t percent = 100 - (((handleC - HANDLE_DERATE_START_C) * (100 - HANDLE_DERATE_MIN_PERCENT)) / (HANDLE_DERATE_END_C - HANDLE_DERATE_START_C));
      if (percent < HANDLE_DERATE_MIN_PERCENT) {
        percent = HANDLE_DERATE_MIN_PERCENT;
      }
      limit = (limit * percent) / 100;
    }
  }
#endif
  return limit;
}

void setOutputx10WattsViaFilters(int32_t x10WattsOut) {
#ifdef SLEW_LIMIT
  static int32_t x10WattsOutLast = 0;
#endif
#ifndef NO_KEEP_AWAKE_PULSE
  static TickType_t lastPowerPulseStart = 0;
  static TickType_t lastPowerPulseEnd   = 0;

  // If the user turns on the option of using an occasional pulse to keep the power bank on
  if (getSettingValue(SettingsOptions::KeepAwakePulse)) {
    const TickType_t powerPulseWait = powerPulseWaitUnit * getSettingValue(SettingsOptions::KeepAwakePulseWait);
    if (xTaskGetTickCount() - lastPowerPulseStart > powerPulseWait) {
      const TickType_t powerPulseDuration = powerPulseDurationUnit * getSettingValue(SettingsOptions::KeepAwakePulseDuration);
      lastPowerPulseStart                 = xTaskGetTickCount();
      lastPowerPulseEnd                   = lastPowerPulseStart + powerPulseDuration;
    }

    // If current PID is less than the pulse level, check if we want to constrain to the pulse as the floor
    if (x10WattsOut < getSettingValue(SettingsOptions::KeepAwakePulse) && xTaskGetTickCount() < lastPowerPulseEnd) {
      x10WattsOut = getSettingValue(SettingsOptions::KeepAwakePulse);
    }
  }

#endif

  // Secondary safety check to forcefully disable header when within ADC noise of top of ADC
  if (getTipRawTemp(0) > (0x7FFF - 32)) {
    x10WattsOut = 0;
  }
  if (heaterThermalRunawayCounter > 8) {
    x10WattsOut = 0;
  }
#ifdef SLEW_LIMIT
  if (x10WattsOut - x10WattsOutLast > SLEW_LIMIT) {
    x10WattsOut = x10WattsOutLast + SLEW_LIMIT;
  }
  if (x10WattsOut < 0) {
    x10WattsOut = 0;
  }
  x10WattsOutLast = x10WattsOut;
#endif
  setTipX10Watts(x10WattsOut);
  resetWatchdog();
}
