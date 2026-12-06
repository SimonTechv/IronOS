#include "OperatingModes.h"
#include "TipThermoModel.h"
#include "main.hpp"
#include "ui_drawing.hpp"

#ifdef OLED_128x32
#ifdef SEQURE_UI_ONLY
#include "Setup.h"
#endif
extern osThreadId GUITaskHandle;
extern osThreadId MOVTaskHandle;
extern osThreadId PIDTaskHandle;

void ui_draw_debug_menu(const uint8_t item_number) {
#ifdef SEQURE_UI_ONLY
  if (item_number == 0) {
    const uint8_t channels[] = {0, 2, 4, 5};
    static uint16_t filteredX16[4] = {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
    static TickType_t lastReading;
    const TickType_t now = xTaskGetTickCount();
    const bool stale = now - lastReading > 2 * TICKS_100MS;
    lastReading = now;
    for (unsigned i = 0; i < 4; ++i) {
      OLED::setCursor((i % 2) * 64, (i / 2) * 16);
      OLED::printNumber(channels[i], 1, FontStyle::SMALL);
      OLED::print(SmallSymbolSpace, FontStyle::SMALL);
      const uint16_t sample = readS20RawADC(channels[i]);
      if (sample == UINT16_MAX) {
        filteredX16[i] = UINT16_MAX;
        for (unsigned j = 0; j < 4; ++j) {
          OLED::print(SmallSymbolMinus, FontStyle::SMALL);
        }
      } else {
        // Exponential moving average, with four fractional bits for sub-count precision.
        uint16_t &average = filteredX16[i];
        if (stale || average == UINT16_MAX) {
          average = sample * 16;
        } else {
          average = (7u * average + 16u * sample + 4) / 8;
        }
        OLED::printNumber((average + 8) / 16, 4, FontStyle::SMALL);
      }
    }
    return;
  }
#endif
  OLED::setCursor(0, 0);                                   // Position the cursor at the 0,0 (top left)
  OLED::print(SmallSymbolVersionNumber, FontStyle::SMALL); // Print version number
  OLED::setCursor(0, 16);                                  // second line
  OLED::print(DebugMenu[item_number], FontStyle::SMALL);
  switch (item_number) {
  case 0: // Build Date
    break;
  case 1: // Device ID
  {
    uint64_t id = getDeviceID();
#ifdef DEVICE_HAS_VALIDATION_CODE
    // If device has validation code; then we want to take over both lines of the screen
    OLED::clearScreen();   // Ensure the buffer starts clean
    OLED::setCursor(0, 0); // Position the cursor at the 0,0 (top left)
    OLED::print(DebugMenu[item_number], FontStyle::SMALL);
    OLED::drawHex(getDeviceValidation(), FontStyle::SMALL, 8);
    OLED::setCursor(0, 16); // second line
#endif
    OLED::drawHex((uint32_t)(id >> 32), FontStyle::SMALL, 8);
    OLED::drawHex((uint32_t)(id & 0xFFFFFFFF), FontStyle::SMALL, 8);
  } break;
  case 2: // ACC Type
    OLED::print(AccelTypeNames[(int)DetectedAccelerometerVersion], FontStyle::SMALL);
    break;
  case 3: // Power Negotiation Status
    OLED::print(PowerSourceNames[getPowerSourceNumber()], FontStyle::SMALL);
    break;
  case 4: // Input Voltage
    printVoltage();
    break;
  case 5: // Temp in °C
    OLED::printNumber(TipThermoModel::getTipInC(), 6, FontStyle::SMALL);
    break;
  case 6: // Handle Temp in °C
  {
#ifdef SEQURE_UI_ONLY
    int32_t handleTemp = readS20HandleTemperatureX10();
    if (handleTemp == INT16_MIN) {
      for (unsigned i = 0; i < 4; ++i) OLED::print(SmallSymbolMinus, FontStyle::SMALL);
      break;
    }
#else
    int32_t handleTemp = getHandleTemperature(0);
#endif
    if (handleTemp < 0) {
      OLED::print(SmallSymbolMinus, FontStyle::SMALL);
      handleTemp = -handleTemp;
    }
    OLED::printNumber(handleTemp / 10, 6, FontStyle::SMALL);
    OLED::print(SmallSymbolDot, FontStyle::SMALL);
    OLED::printNumber(handleTemp % 10, 1, FontStyle::SMALL);
  } break;
  case 7: // Max Temp Limit in °C
    OLED::printNumber(TipThermoModel::getTipMaxInC(), 6, FontStyle::SMALL);
    break;
  case 8: // System Uptime
    OLED::printNumber(xTaskGetTickCount() / TICKS_100MS, 8, FontStyle::SMALL);
    break;
  case 9: // Movement Timestamp
    OLED::printNumber(lastMovementTime / TICKS_100MS, 8, FontStyle::SMALL);
    break;
  case 10:                                                              // Tip Resistance in Ω
    OLED::printNumber(getTipResistanceX10() / 10, 6, FontStyle::SMALL); // large to pad over so that we cover ID left overs
    OLED::print(SmallSymbolDot, FontStyle::SMALL);
    OLED::printNumber(getTipResistanceX10() % 10, 1, FontStyle::SMALL);
    break;
  case 11: // Raw Tip in µV
    OLED::printNumber(TipThermoModel::convertTipRawADCTouV(getTipRawTemp(0), true), 8, FontStyle::SMALL);
    break;
  case 12: // Tip Cold Junction Compensation Offset in µV
    OLED::printNumber(getSettingValue(TipThermoModel::calibrationOffsetSetting()), 8, FontStyle::SMALL);
    break;
  case 13: // High Water Mark for GUI
    OLED::printNumber(uxTaskGetStackHighWaterMark(GUITaskHandle), 8, FontStyle::SMALL);
    break;
  case 14: // High Water Mark for Movement Task
    OLED::printNumber(uxTaskGetStackHighWaterMark(MOVTaskHandle), 8, FontStyle::SMALL);
    break;
  case 15: // High Water Mark for PID Task
    OLED::printNumber(uxTaskGetStackHighWaterMark(PIDTaskHandle), 8, FontStyle::SMALL);
    break;
    break;
#ifdef HALL_SENSOR
  case 16: // Raw Hall Effect Value
  {
    int16_t hallEffectStrength = getRawHallEffect();
    if (hallEffectStrength < 0) {
      hallEffectStrength = -hallEffectStrength;
    }
    OLED::printNumber(hallEffectStrength, 6, FontStyle::SMALL);
  } break;
#endif

#ifdef MCU_TEMP_CUTOFF_C
  case 17: // MCU die temperature in C (referenced to the handle NTC at boot)
  {
    int16_t dieTemp = getMCUTemperatureC();
    if (dieTemp < 0) {
      OLED::print(SmallSymbolMinus, FontStyle::SMALL);
      dieTemp = -dieTemp;
    }
    OLED::printNumber(dieTemp, 6, FontStyle::SMALL);
  } break;
#endif

#ifdef DUAL_TIP_SOCKETS
  case 18: // Active tip socket
    OLED::printNumber(getActiveTipChannel() + 1, 6, FontStyle::SMALL);
    break;
  case 19: // Raw reading of the other socket
    OLED::printNumber(TipThermoModel::convertTipRawADCTouV(getInactiveTipRawTemp(), true), 8, FontStyle::SMALL);
    break;
#endif

  default:
    break;
  }
}
#endif
