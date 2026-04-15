
#ifndef __MULTILATERATION_H
#define __MULTILATERATION_H

#include "main.h"
#include "arm_math.h"
#include "parameters.h"

// Function to calculate the 2D/3D position of the acoustic source
void calculate_position(int32_t tdoa_01, int32_t tdoa_02, float32_t *x_out, float32_t *y_out, float32_t *z_out);

#endif // __MULTILATERATION_H
