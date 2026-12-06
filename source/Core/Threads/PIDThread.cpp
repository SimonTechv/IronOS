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

#ifdef POW_PD
#if POW_PD == 1
#include "USBPD.h"
#endif
#endif

TaskHandle_t               pidTaskNotification         = NULL;
volatile TemperatureType_t currentTempTargetDegC       = 0; // Current temperature target in C
int32_t                    powerSupplyWattageLimit     = 0;
uint8_t                    heaterThermalRunawayCounter = 0;

#ifdef MODEL_S20
#include "HUB238.hpp"
#include "Setup.h"

static volatile uint16_t s20TipTemperature;
static volatile uint8_t s20HeaterFault;
static volatile uint16_t s20HeaterFaultADC;
static volatile bool s20SessionRequested;
static volatile TickType_t s20CommandUpdated;

extern "C" uint16_t getS20TipTemperatureC() { return s20TipTemperature; }
extern "C" uint8_t getS20HeaterFault() { return s20HeaterFault; }
extern "C" uint16_t getS20HeaterFaultADC() { return s20HeaterFaultADC; }

extern "C" void refreshS20HeatCommand() {
  s20CommandUpdated = xTaskGetTickCount();
  s20SessionRequested = true;
}

extern "C" void endS20HeatSession() {
  currentTempTargetDegC = 0;
  s20SessionRequested = false;
}

static volatile uint16_t s20PowerLimitX10;

int32_t getX10WattageLimits() { return s20PowerLimitX10; }

static int s20PowerBudgetMilliwatts(uint16_t measuredVoltageX10, int onPowerMilliwatts) {
  uint8_t pdVoltage = 0;
  uint16_t pdCurrentX100 = 0;
  if (!hub238_readS20Power(pdVoltage, pdCurrentX100) && measuredVoltageX10 > 55) {
    return 0;
  }

  int budget = HARDWARE_MAX_WATTAGE_X10 * 100;
  if (pdVoltage) {
    const int voltageDifference = static_cast<int>(measuredVoltageX10) - pdVoltage * 10;
    if (pdVoltage > USB_PD_VMAX || voltageDifference < -8 || voltageDifference > 8) {
      // During PDO changes, wait for the measured rail to match the contract.
      return 0;
    }
    const int pdBudget = pdVoltage * pdCurrentX100 * 10;
    if (budget > pdBudget) budget = pdBudget;
  }
  const uint16_t userLimit = getSettingValue(SettingsOptions::PowerLimit);
  if (userLimit && budget > userLimit * 1000) budget = userLimit * 1000;

  const int timerBudget = onPowerMilliwatts * S20_MAX_PULSE_MS / S20_HEAT_PERIOD_MS;
  return budget < timerBudget ? budget : timerBudget;
}

void startPIDTask(void const *argument __unused) {
  constexpr TickType_t period = pdMS_TO_TICKS(S20_HEAT_PERIOD_MS);
  constexpr int coldTipADC = 115; // Midpoint of 113 and 117 measured cold on this board.
  constexpr int handleCutoffX10 = 800;
  constexpr int tipOvertempC = MAX_TEMP_C + 20;
  constexpr unsigned minimumRiseEnergyMilliJoules = 8000;
  bool haveHeated = false;
  uint16_t pendingOvertempADC = 0;
  int integralMilliwatts = 0;
  unsigned startupEnergyMilliJoules = 0;
  uint16_t startupTip = 0;
  TickType_t lastRise = 0;
  uint16_t riseReference = 0;

  for (;;) {
    TickType_t cycle = xTaskGetTickCount();
    sampleS20Inputs();
    const uint16_t tip = readS20RawADC(0);
    const int16_t handle = readS20HandleTemperatureX10();
    const bool tipValid = tip >= 25 && tip < 4000;
    if (tipValid && handle != INT16_MIN) {
      const int deltaC = (static_cast<int>(tip) - coldTipADC) * 55 / 393;
      const int temperature = handle / 10 + deltaC;
      s20TipTemperature = temperature > 0 ? temperature : 0;
    } else {
      s20TipTemperature = 0;
    }

    const int target = currentTempTargetDegC;
    unsigned pulseMs = 0;
    int averageMilliwatts = 0;
    if (!s20SessionRequested) {
      haveHeated = false;
      s20HeaterFault = 0;
      s20PowerLimitX10 = 0;
    }

    if (!s20SessionRequested || target <= 0) {
      pendingOvertempADC = 0;
      integralMilliwatts = 0;
      startupEnergyMilliJoules = 0;
      startupTip = tip;
      lastRise = cycle;
      riseReference = tip;
    } else if (!s20HeaterFault) {
      const uint16_t vinX10 = getInputVoltageX10(0, 0);
      if (!tipValid) {
        s20HeaterFault = 1;
      } else if (handle < 0 || handle >= handleCutoffX10) {
        s20HeaterFault = 2;
      } else if (vinX10 > USB_PD_VMAX * 10 + 5) {
        s20HeaterFault = 3;
      } else if (haveHeated && s20TipTemperature >= tipOvertempC) {
        // Omit the next heater pulse immediately. Latch the trip only if the
        // temperature is still high at the next sample with the heater off.
        if (pendingOvertempADC) {
          s20HeaterFaultADC = tip > pendingOvertempADC ? tip : pendingOvertempADC;
          s20HeaterFault = 5;
        }
        pendingOvertempADC = tip;
        integralMilliwatts = 0;
      } else if (xTaskGetTickCount() - s20CommandUpdated > 2 * TICKS_SECOND) {
        s20HeaterFault = 7;
      } else if (vinX10 >= 45) {
        pendingOvertempADC = 0;
        const int onPowerMilliwatts = vinX10 * vinX10 * 100 / TIP_RESISTANCE;
        const int powerLimit = s20PowerBudgetMilliwatts(vinX10, onPowerMilliwatts);
        s20PowerLimitX10 = powerLimit / 100;

        // The PD status read may wait on the shared I2C bus.
        if (powerLimit && target == currentTempTargetDegC && s20SessionRequested &&
            xTaskGetTickCount() - s20CommandUpdated <= 2 * TICKS_SECOND) {
          const int setpoint = target > MAX_TEMP_C ? MAX_TEMP_C : target;
          const int error = setpoint - s20TipTemperature;
          const int proportionalMilliwatts = error * 190;
          if (error < 0 || integralMilliwatts + proportionalMilliwatts < powerLimit) {
            integralMilliwatts += error;
          }
          if (integralMilliwatts < 0) integralMilliwatts = 0;
          if (integralMilliwatts > powerLimit) integralMilliwatts = powerLimit;
          int command = proportionalMilliwatts + integralMilliwatts;
          if (command < 0 || error < -3) command = 0;
          if (command > powerLimit) command = powerLimit;
          pulseMs = command * S20_HEAT_PERIOD_MS / onPowerMilliwatts;

          if (startupEnergyMilliJoules != UINT32_MAX) {
            if (error <= 10 || !haveHeated) {
              startupEnergyMilliJoules = 0;
              startupTip = tip;
            } else if (tip >= startupTip + 8) {
              startupEnergyMilliJoules = UINT32_MAX;
            } else if (tip < startupTip) {
              startupTip = tip;
            }
            if (startupEnergyMilliJoules != UINT32_MAX &&
                startupEnergyMilliJoules >= minimumRiseEnergyMilliJoules) {
              s20HeaterFault = 4;
            }
          }
          if (error <= 15 || !pulseMs || command < powerLimit / 2 || tip >= riseReference + 8) {
            lastRise = cycle;
            riseReference = tip;
          } else if (cycle - lastRise >= THERMAL_RUNAWAY_TIME_SEC * TICKS_SECOND) {
            s20HeaterFault = 4;
          }

          if (pulseMs && !s20HeaterFault) {
            // Pace from the actual pulse start, including after any delay on the I2C bus.
            cycle = xTaskGetTickCount();
            if (pulseS20Heater(pulseMs)) {
              haveHeated = true;
              if (error > 10 && startupEnergyMilliJoules != UINT32_MAX) {
                startupEnergyMilliJoules += pulseMs * onPowerMilliwatts / 1000;
              }
              averageMilliwatts = pulseMs * onPowerMilliwatts / S20_HEAT_PERIOD_MS;
            } else {
              s20HeaterFault = 6;
            }
          }
        } else {
          integralMilliwatts = 0;
          lastRise = cycle;
          riseReference = tip;
        }
      } else {
        pendingOvertempADC = 0;
        s20PowerLimitX10 = 0;
        integralMilliwatts = 0;
        lastRise = cycle;
        riseReference = tip;
      }
    }

    x10WattHistory.update(averageMilliwatts / 100);
    resetWatchdog();
    vTaskDelayUntil(&cycle, period);
  }
}

#else

static TickType_t powerPulseWaitUnit     = 25 * TICKS_100MS;
static TickType_t powerPulseDurationUnit = (5 * TICKS_100MS) / 2;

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

  currentTempTargetDegC = 0; // Force start with no output (off). If in sleep / soldering this will
                             // be over-ridden rapidly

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
        // Cap the max set point to 450C
        if (PIDTempTarget > 450) {
          // Maximum allowed output
          PIDTempTarget = 450;
        }
        // Safety check that not aiming higher than current tip can measure
        if (PIDTempTarget > TipThermoModel::getTipMaxInC()) {
          PIDTempTarget = TipThermoModel::getTipMaxInC();
        }

        x10WattsOut = getPIDResultX10Watts(PIDTempTarget, currentTipTempInC);
        detectThermalRunaway(currentTipTempInC, x10WattsOut);
      } else {
        detectThermalRunaway(currentTipTempInC, 0);
      }
      setOutputx10WattsViaFilters(x10WattsOut);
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
      integration_running_sum += (target_delta * (T)interval_ms * Ki) / 1000;
    }

    // We constrain integration_running_sum to limit windup
    // This is not overly required for most use cases but can prevent large overshoot in constrained implementations
    if (integration_running_sum > integral_limit_scale * max_output) {
      integration_running_sum = integral_limit_scale * max_output;
    } else if (integration_running_sum < -integral_limit_scale * max_output) {
      integration_running_sum = -integral_limit_scale * max_output;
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

  const TickType_t interval = (xTaskGetTickCount() - lastCall);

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
  if (powerSupplyWattageLimit && limit > powerSupplyWattageLimit * 10) {
    limit = powerSupplyWattageLimit * 10;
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
  static TickType_t lastPowerPulseStart = 0;
  static TickType_t lastPowerPulseEnd   = 0;
#ifdef SLEW_LIMIT
  static int32_t x10WattsOutLast = 0;
#endif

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

#endif
