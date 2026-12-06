#include "HUB238.hpp"
#include "OLED.hpp"
#include "OperatingModes.h"
#include "ui_drawing.hpp"
#if POW_PD_EXT == 1
#ifdef HAS_POWER_DEBUG_MENU
OperatingMode showPDDebug(const ButtonState buttons, guiContext *cxt) {
  // Print out the USB-PD state
  // Basically this is like the Debug menu, but instead we want to print out the PD status
  uint16_t *screen = &(cxt->scratch_state.state1);

  if (*screen > 6) {
    *screen = 0;
  }
  if (*screen == 0) {
    // Print the PD Debug state
    uint16_t temp = hub238_debug_state();
#ifdef SEQURE_UI_ONLY
    OLED::setCursor(0, 0);
    OLED::print(SmallSymbolPDDebug, FontStyle::SMALL);
    OLED::setCursor(0, 16);
    OLED::print(SmallSymbolState, FontStyle::SMALL);
    OLED::print(SmallSymbolSpace, FontStyle::SMALL);
    if (temp == 0xFFFF) {
      OLED::print(SmallSymbolMinus, FontStyle::SMALL);
      OLED::print(SmallSymbolMinus, FontStyle::SMALL);
    } else {
      const uint8_t response = (temp >> 3) & 7;
      OLED::printNumber(response, 1, FontStyle::SMALL);
      OLED::print(SmallSymbolSpace, FontStyle::SMALL);
      OLED::printNumber(response == 1 ? hub238_source_voltage() : 0, 2, FontStyle::SMALL, true);
      OLED::print(SmallSymbolVolts, FontStyle::SMALL);
    }
#else
    ui_draw_usb_pd_debug_state(0, temp);
#endif
  } else {

    // Print out the Proposed power options one by one
    const uint8_t voltages[]  = {5, 9, 12, 15, 18, 20};
    uint16_t      voltage     = voltages[*screen - 1];
    uint16_t      currentx100 = hub238_getVoltagePDOCurrent(voltage);

    ui_draw_usb_pd_debug_pdo(*screen, 0, voltage, currentx100, 0);
  }

  if (buttons == BUTTON_B_SHORT) {
    return OperatingMode::InitialisationDone;
  } else if (buttons == BUTTON_F_SHORT) {
    *screen++;
  }

  return OperatingMode::UsbPDDebug;
}
#endif
#endif
