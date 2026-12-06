/*
 * Setup.h
 *
 *  Created on: 29Aug.,2017
 *      Author: Ben V. Brown
 */

#ifndef SETUP_H_
#define SETUP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdbool.h>

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern DMA_HandleTypeDef hdma_adc1;

extern IWDG_HandleTypeDef hiwdg;

extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3; // Buzzer tone generator
void                     Setup_HAL();
#ifdef SEQURE_UI_ONLY
void                     sampleS20Inputs(void);
uint16_t                 readS20RawADC(uint8_t channel);
uint16_t                 getS20TipTemperatureC(void);
uint8_t                  getS20HeaterFault(void);
uint16_t                 getS20HeaterFaultADC(void);
void                     refreshS20HeatCommand(void);
void                     endS20HeatSession(void);
int16_t                  readS20HandleTemperatureX10(void);
bool                     pulseS20Heater(uint8_t milliseconds);
#endif
uint16_t                 getADCHandleTemp(uint8_t sample);
uint16_t                 getADCVin(uint8_t sample);
int16_t                  getMCUTemperatureC(void);
void                     calibrateMCUTemperature(int16_t handleTemperatureC);
bool                     getT12SocketHasTip(void);                     // T12 socket reads a tip
bool                     getTipSocketsShorted(void);                   // Both sockets read a tip
void                     HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim); // Since the hal header file does not define this one

#ifdef __cplusplus
}
#endif

#endif /* SETUP_H_ */
