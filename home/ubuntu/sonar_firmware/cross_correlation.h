
#ifndef __CROSS_CORRELATION_H
#define __CROSS_CORRELATION_H

#include "main.h"
#include "arm_math.h"
#include "parameters.h"

// Function to compute TDOA between two signals
int32_t compute_tdoa(float32_t *sig_ref, float32_t *sig_other, uint32_t length);

// Function to compute TDOA for all hydrophone pairs (H0-H1, H0-H2)
void compute_all_tdoa(float32_t *h0, float32_t *h1, float32_t *h2, uint32_t length, int32_t *tdoa_01, int32_t *tdoa_02);

#endif // __CROSS_CORRELATION_H
