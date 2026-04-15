
#ifndef __DSP_PIPELINE_H
#define __DSP_PIPELINE_H

#include "main.h"
#include "parameters.h"
#include "arm_math.h"

// Function prototype for the DSP pipeline
void run_dsp_pipeline(uint16_t *raw_adc_0, uint16_t *raw_adc_1, uint16_t *raw_adc_2, float32_t *out_0, float32_t *out_1, float32_t *out_2, uint32_t length);

#endif // __DSP_PIPELINE_H
