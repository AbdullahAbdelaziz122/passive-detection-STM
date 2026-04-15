'''
#ifndef __PARAMETERS_H
#define __PARAMETERS_H

#include <stdint.h>

// System-wide constants
#define SOUND_SPEED             1480.0f     // Speed of sound in water (m/s)
#define SAMPLING_FREQ           100000.0f   // ADC sampling frequency (Hz)
#define SAMPLE_LENGTH           1024        // Number of samples per ADC buffer

// ADC specific constants
#define ADC_VREF                3.3f        // ADC reference voltage (V)
#define ADC_BIAS_VOLTAGE        1.6f        // Analog front-end DC bias voltage (V)
#define ADC_RESOLUTION_BITS     16          // ADC resolution in bits
#define ADC_MAX_COUNT           ((1 << ADC_RESOLUTION_BITS) - 1) // Maximum ADC count for 16-bit resolution

// Hydrophone positions (relative to H0 at origin)
#define H0_X                    0.0f
#define H0_Y                    0.0f
#define H0_Z                    0.0f

#define H1_X                    0.5f        // H1 at 0.5m on X-axis
#define H1_Y                    0.0f
#define H1_Z                    0.0f

#define H2_X                    0.0f        // H2 at 0.5m on Y-axis
#define H2_Y                    0.5f
#define H2_Z                    0.0f

#endif // __PARAMETERS_H
'''
