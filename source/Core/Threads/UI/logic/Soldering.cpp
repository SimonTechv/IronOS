
#include "OperatingModes.h"
#include "SolderingCommon.h"
#include "ui_drawing.hpp"

OperatingMode gui_thermalRunaway(const ButtonState buttons, guiContext *cxt) {
  setHeaterTarget(0);
  auto message = Tr->WarningThermalRunaway;
#ifdef MODEL_S20
  switch (getHeaterFault()) {
  case HeaterFault::TipSensor:
    message = Tr->WarningS20TipSensor;
    break;
  case HeaterFault::HandleSensor:
    message = Tr->WarningS20HandleSensor;
    break;
  case HeaterFault::InputOvervoltage:
    message = Tr->WarningS20InputOvervoltage;
    break;
  case HeaterFault::TipOvertemperature:
    message = Tr->WarningS20TipOvertemperature;
    break;
  case HeaterFault::HeaterTimer:
    message = Tr->WarningS20HeaterTimer;
    break;
  case HeaterFault::CommandTimeout:
    message = Tr->WarningS20CommandTimeout;
    break;
  default:
    break;
  }
#endif
  warnUser(translatedString(message), buttons);
#ifdef MODEL_S20
  if (getHeaterFault() == HeaterFault::TipOvertemperature) {
    OLED::setCursor(0, 16);
    OLED::printNumber(getHeaterFaultADC(), 4, FontStyle::SMALL);
  }
#endif
  if (buttons == BUTTON_NONE) {
    cxt->scratch_state.state1 = 1;
  } else if (cxt->scratch_state.state1 && (buttons == BUTTON_B_SHORT || buttons == BUTTON_B_LONG || buttons == BUTTON_BOTH)) {
    acknowledgeHeaterFault();
    return OperatingMode::HomeScreen;
  }
  return OperatingMode::ThermalRunaway;
}

// State 1 = button locking  (0:unlocked+released, 1:unlocked, 2:locked, 3:locked+released)
// State 2 = boost mode
// State 3 = buzzer timer

OperatingMode handleSolderingButtons(const ButtonState buttons, guiContext *cxt) {
  if (cxt->scratch_state.state1 >= 2) {
    // Buttons are currently locked
    if (buttons == BUTTON_BOTH_LONG) {
      if (cxt->scratch_state.state1 == 3) {
        // Unlocking
        if (warnUser(translatedString(Tr->UnlockingKeysString), buttons)) {
          cxt->scratch_state.state1 = 1;
          cxt->scratch_state.state7 = 0;
        }
      } else {
        warnUser(translatedString(Tr->LockingKeysString), buttons);
      }
      return OperatingMode::Soldering;
    }
    if (cxt->scratch_state.state7 != 0) {
      // show locked until timer is up
      if (xTaskGetTickCount() >= cxt->scratch_state.state7) {
        cxt->scratch_state.state7 = 0;
      } else {
        warnUser(translatedString(Tr->WarningKeysLockedString), buttons);
        return OperatingMode::Soldering;
      }
    }
    switch (buttons) {
    case BUTTON_NONE:
      cxt->scratch_state.state1 = 3;
      cxt->scratch_state.state2 = 0;
      break;
    case BUTTON_F_LONG:
      if (getSettingValue(SettingsOptions::BoostTemp) && (getSettingValue(SettingsOptions::LockingMode) == lockingMode_t::BOOST)) {
        cxt->scratch_state.state2 = 1;
        break;
      }
    /*Fall through*/
    default: // Set timer for and display a lock warning
      cxt->scratch_state.state7 = xTaskGetTickCount() + TICKS_SECOND;
      warnUser(translatedString(Tr->WarningKeysLockedString), buttons);
      break;
    }
    return OperatingMode::Soldering;
  }

  bool detailedView = getSettingValue(SettingsOptions::DetailedIDLE) && getSettingValue(SettingsOptions::DetailedSoldering);
  // otherwise we are unlocked
  switch (buttons) {
  case BUTTON_NONE:
    cxt->scratch_state.state2 = 0;
    cxt->scratch_state.state1 = 0;
    break;
  case BUTTON_BOTH:
  /*Fall through*/
  case BUTTON_B_LONG:
    cxt->transitionMode = detailedView ? TransitionAnimation::None : TransitionAnimation::Right;
    return OperatingMode::HomeScreen;
  case BUTTON_F_LONG:
    // if boost mode is enabled turn it on
    if (getSettingValue(SettingsOptions::BoostTemp)) {
      cxt->scratch_state.state2 = 1;
    }
    break;
  case BUTTON_F_SHORT:
  case BUTTON_B_SHORT:
    cxt->transitionMode = TransitionAnimation::Left;
    return OperatingMode::TemperatureAdjust;
  case BUTTON_BOTH_LONG:
    if (getSettingValue(SettingsOptions::LockingMode)) {
      // Lock buttons
      if (cxt->scratch_state.state1 == 0) {
        if (warnUser(translatedString(Tr->LockingKeysString), buttons)) {
          cxt->scratch_state.state1 = 2;
        }
      } else {
        // FIXME should be WarningKeysUnlockedString
        warnUser(translatedString(Tr->UnlockingKeysString), buttons);
      }
    }
    break;
  default:
    break;
  }
  return OperatingMode::Soldering;
}

OperatingMode gui_solderingMode(const ButtonState buttons, guiContext *cxt) {
  /*
   * * Soldering (gui_solderingMode)
   * -> Main loop where we draw temp, and animations
   * --> User presses buttons and they goto the temperature adjust screen
   * ---> Display the current setpoint temperature
   * ---> Use buttons to change forward and back on temperature
   * ---> Both buttons or timeout for exiting
   * --> Long hold front button to enter boost mode
   * ---> Just temporarily sets the system into the alternate temperature for
   * PID control
   * --> Long hold back button to exit
   * --> Double button to exit
   * --> Long hold double button to toggle key lock
   */

  // Update the setpoints for the temperature
  if (cxt->scratch_state.state2) {
    if (getSettingValue(SettingsOptions::TemperatureInF)) {
      setHeaterTarget(TipThermoModel::convertFtoC(getSettingValue(SettingsOptions::BoostTemp)));
    } else {
      setHeaterTarget((getSettingValue(SettingsOptions::BoostTemp)));
    }
  } else {
    if (getSettingValue(SettingsOptions::TemperatureInF)) {
      setHeaterTarget(TipThermoModel::convertFtoC(getSettingValue(SettingsOptions::SolderingTemp)));
    } else {
      setHeaterTarget((getSettingValue(SettingsOptions::SolderingTemp)));
    }
  }

  // Update status
  int error = currentTempTargetDegC - TipThermoModel::getTipInC();
  if (error >= -10 && error <= 10) {
    // converged; beep once per soldering session, the first time the set point is reached
    if (!cxt->scratch_state.state5) {
      setBuzzer(true);
      cxt->scratch_state.state3 = xTaskGetTickCount() + TICKS_SECOND / 3;
      cxt->scratch_state.state5 = true;
    }
    setStatusLED(LED_HOT);
  } else {
    setStatusLED(LED_HEATING);
  }
  if (cxt->scratch_state.state3 != 0 && xTaskGetTickCount() >= cxt->scratch_state.state3) {
    setBuzzer(false);
  }

  // Draw in the screen details
  if (getSettingValue(SettingsOptions::DetailedSoldering)) {
    ui_draw_soldering_power_status(cxt->scratch_state.state2);
  } else {
    ui_draw_soldering_basic_status(cxt->scratch_state.state2);
  }

  const bool detailedView = getSettingValue(SettingsOptions::DetailedIDLE) && getSettingValue(SettingsOptions::DetailedSoldering);
  // Check if we should bail due to undervoltage for example
  if (checkExitSoldering()) {
    setBuzzer(false);
    cxt->transitionMode = detailedView ? TransitionAnimation::None : TransitionAnimation::Right;
    return OperatingMode::HomeScreen;
  }
#ifdef NO_SLEEP_MODE
  if (shouldShutdown()) {
    // shutdown
    setHeaterTarget(0);
    setBuzzer(false);
    cxt->transitionMode   = detailedView ? TransitionAnimation::None : TransitionAnimation::Right;
    return OperatingMode::HomeScreen;
  }
#else
  if (shouldBeSleeping()) {
    return OperatingMode::Sleeping;
  }
#endif

  if (heaterThermalRunawayCounter > 8) {
    setHeaterTarget(0); // heater control off
    cxt->transitionMode         = TransitionAnimation::Right;
    return OperatingMode::ThermalRunaway;
  }
  const OperatingMode nextMode = handleSolderingButtons(buttons, cxt);
  if (nextMode != OperatingMode::Soldering) {
    setHeaterTarget(0);
  }
  return nextMode;
}
