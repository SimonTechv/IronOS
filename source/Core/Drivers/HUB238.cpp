#include "HUB238.hpp"
#include "I2CBB2.hpp"
#include "Utils.hpp"
#include "configuration.h"
#include "main.hpp"

#if POW_PD_EXT == 1
// Published by the power thread; all other tasks only read the cache.
static volatile uint16_t status = UINT16_MAX;
#ifdef MODEL_S20
static volatile TickType_t contractUpdated;
#endif
static constexpr uint8_t pdoVoltages[] = {5, 9, 12, 15, 18, 20};
static volatile uint16_t pdoCurrents[sizeof(pdoVoltages)];
static volatile uint8_t haveSelected = UINT8_MAX;

bool hub238_probe() { return status != UINT16_MAX; }
uint16_t hub238_debug_state() { return status; }

uint16_t pdo_slot_to_currentx100(uint8_t temp) {
  temp = temp & 0b1111;
  switch (temp) {
  case 0b0000:
    return 50;
  case 0b0001:
    return 70;
  case 0b0010:
    return 100;
  case 0b0011:
    return 125;
  case 0b0100:
    return 150;
  case 0b0101:
    return 175;
  case 0b0110:
    return 200;
  case 0b0111:
    return 225;
  case 0b1000:
    return 250;
  case 0b1001:
    return 275;
  case 0b1010:
    return 300;
  case 0b1011:
    return 325;
  case 0b1100:
    return 350;
  case 0b1101:
    return 400;
  case 0b1110:
    return 450;
  case 0b1111:
    return 500;
  default:
    return 0;
  }
}
uint16_t hub238_getVoltagePDOCurrent(uint8_t voltage) {
  for (unsigned i = 0; i < sizeof(pdoVoltages); ++i) {
    if (pdoVoltages[i] == voltage) {
      return pdoCurrents[i];
    }
  }
  return 0;
}

static void refreshPDOs() {
  for (unsigned i = 0; i < sizeof(pdoVoltages); ++i) {
    uint8_t value = 0;
    pdoCurrents[i] = I2CBB2::Mem_Read(HUB238_ADDR, HUB238_REG_SRC_PDO_5V + i, &value, 1) &&
                     (value & HUB238_PDO_DETECTED) ? pdo_slot_to_currentx100(value) : 0;
  }
}

static void refreshContract() {
  uint8_t status0 = 0;
  uint8_t status1 = 0;
  const bool valid = I2CBB2::Mem_Read(HUB238_ADDR, HUB238_REG_PD_STATUS0, &status0, 1) &&
                     I2CBB2::Mem_Read(HUB238_ADDR, HUB238_REG_PD_STATUS1, &status1, 1);
  taskENTER_CRITICAL();
  status = valid ? (static_cast<uint16_t>(status0) << 8) | status1 : UINT16_MAX;
#ifdef MODEL_S20
  contractUpdated = xTaskGetTickCount();
  const uint16_t voltage = hub238_source_voltage();
  powerSupplyWattageLimit = voltage <= USB_PD_VMAX ? voltage * hub238_source_currentX100() / 10 : 0;
#endif
  taskEXIT_CRITICAL();
}

static uint8_t findBestPDO(uint8_t &selectedVoltage, uint16_t &currentX100) {
  static constexpr uint8_t pdoCodes[] = {0b0001, 0b0010, 0b0011, 0b1000, 0b1001, 0b1010};
  for (unsigned i = sizeof(pdoVoltages) - 1; i > 0; --i) {
    const uint8_t voltage = pdoVoltages[i];
    if (voltage <= USB_PD_VMAX) {
      const uint16_t current = pdoCurrents[i];
      if (current && current / 10 >= Utils::RequiredCurrentForTipAtVoltage(voltage * 10)) {
        selectedVoltage = voltage;
        currentX100 = current;
        return pdoCodes[i];
      }
    }
  }
  selectedVoltage = 5;
  currentX100 = pdoCurrents[0];
  return pdoCodes[0];
}

void hub238_check_negotiation() {
  const bool wasPresent = hub238_probe();
  refreshContract();
  static TickType_t lastPDORefresh;
  const TickType_t now = xTaskGetTickCount();
  if (hub238_probe() && (!wasPresent || now - lastPDORefresh >= TICKS_SECOND)) {
    refreshPDOs();
    lastPDORefresh = now;
  }
  if (!hub238_probe()) {
    haveSelected = UINT8_MAX;
    if (wasPresent) {
      for (auto &current : pdoCurrents) {
        current = 0;
      }
    }
  }
  // Dont do anything for first 2 seconds as its internal state machine corrupts if we ask it to change too fast

  if (xTaskGetTickCount() < 2000) {
    return;
  }
  // Want to check if there is a better PDO to be using
  // First, exit early if we already have changed _or_ no PD
  // Even if it negotiates the same voltage as we want, we still re-run it as that makes it ignore the resistor
  // and instead ask for max amps
  if (haveSelected != 0xFF || !hub238_has_negotiated() || hub238_source_voltage() == 0) {
    return;
  }
  uint8_t currentPDO = 0;
  vTaskDelay(5);

  uint8_t selectedVoltage = 0;
  uint16_t currentX100 = 0;
  const uint8_t bestPDO = findBestPDO(selectedVoltage, currentX100);
#ifndef MODEL_S20
  // The default 5 V budget is 10 W. At higher voltages reserve 2 W overhead.
  powerSupplyWattageLimit = selectedVoltage == 5 ? 100 : (selectedVoltage * currentX100 / 100 - 2) * 10;
#endif

  if (I2CBB2::Mem_Read(HUB238_ADDR, HUB238_REG_SRC_PDO, &currentPDO, 1) == true) {
    currentPDO >>= 4; // grab upper bits
    if (currentPDO == bestPDO) {
      haveSelected = bestPDO;
      return;
    }
    currentPDO = bestPDO << 4;
    if (I2CBB2::Mem_Write(HUB238_ADDR, HUB238_REG_SRC_PDO, &currentPDO, 1) == true) {

      currentPDO = 0x01; // request for new PDO
      if (I2CBB2::Mem_Write(HUB238_ADDR, HUB238_REG_GO_COMMAND, &currentPDO, 1) == true) {
        haveSelected = bestPDO;
        vTaskDelay(50);
        refreshContract();
        return;
      }
    }
  }
}
bool hub238_has_run_selection() { return haveSelected != 0xFF; }

bool hub238_has_negotiated() {
  return ((status >> 3) & 0b111) == 0b001;
}

uint16_t hub238_source_voltage() {
#ifdef MODEL_S20
  if (xTaskGetTickCount() - contractUpdated >= S20_PD_CACHE_TIMEOUT_MS * TICKS_SECOND / 1000) {
    return 0; // PID will only allow the measured 5 V fallback without a fresh contract.
  }
#endif
  const uint16_t snapshot = status;
  if (snapshot == UINT16_MAX) {
    return 0;
  }
  const uint8_t code = snapshot >> 12;
  if (code == 0) {
    return 0;
  }
  return code <= sizeof(pdoVoltages) ? pdoVoltages[code - 1] : UINT16_MAX;
}

uint16_t hub238_source_currentX100() {
  const uint16_t snapshot = status;
  return snapshot == UINT16_MAX ? 10 : pdo_slot_to_currentx100(snapshot >> 8);
}
#endif
