
#ifndef __ADC_CONFIG_H
#define __ADC_CONFIG_H

#include "main.h"
#include "parameters.h"

// External declarations for ADC handles
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

// External declarations for DMA handles
extern DMA_HandleTypeDef hdma_adc1;
extern DMA_HandleTypeDef hdma_adc2;
extern DMA_HandleTypeDef hdma_adc3;

// Function prototypes
void MX_ADC1_Init(void);
void MX_ADC2_Init(void);
void MX_ADC3_Init(void);
void MX_DMA_Init(void);
void MX_TIM_ADC_Trigger_Init(void);

#endif // __ADC_CONFIG_H
