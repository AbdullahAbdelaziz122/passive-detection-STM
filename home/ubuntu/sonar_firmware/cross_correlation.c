
#include "cross_correlation.h"

// Temporary buffer for cross-correlation results
// The size of the correlation output is (length_sig_ref + length_sig_other - 1)
// Since sig_ref and sig_other have the same length, it's (2 * length - 1)
static float32_t corr_output_buffer[2 * SAMPLE_LENGTH - 1];

/**
  * @brief Computes the Time Difference of Arrival (TDOA) between two signals
  *        using cross-correlation.
  * @param sig_ref Pointer to the reference signal buffer.
  * @param sig_other Pointer to the other signal buffer.
  * @param length Length of the signal buffers.
  * @retval TDOA in samples (signed integer, centered around zero).
  */
int32_t compute_tdoa(float32_t *sig_ref, float32_t *sig_other, uint32_t length)
{
    float32_t maxValue;
    uint32_t maxIndex;

    // Compute cross-correlation using CMSIS-DSP function
    // The output buffer size is (2 * length - 1)
    arm_correlate_f32(sig_ref, length, sig_other, length, corr_output_buffer);

    // Find the index of the maximum value in the correlation result
    // The correlation result has (2 * length - 1) samples
    arm_max_f32(corr_output_buffer, (2 * length - 1), &maxValue, &maxIndex);

    // Calculate the lag (TDOA in samples)
    // The correlation function arm_correlate_f32 produces an output where the zero lag
    // corresponds to the index (length - 1). So, to get the actual lag relative to zero,
    // we subtract (length - 1) from the maxIndex.
    return (int32_t)maxIndex - (int32_t)(length - 1);
}

/**
  * @brief Computes TDOA for hydrophone pairs H0-H1 and H0-H2.
  * @param h0 Pointer to hydrophone 0 signal buffer.
  * @param h1 Pointer to hydrophone 1 signal buffer.
  * @param h2 Pointer to hydrophone 2 signal buffer.
  * @param length Length of the signal buffers.
  * @param tdoa_01 Pointer to store TDOA between H0 and H1.
  * @param tdoa_02 Pointer to store TDOA between H0 and H2.
  * @retval None
  */
void compute_all_tdoa(float32_t *h0, float32_t *h1, float32_t *h2, uint32_t length, int32_t *tdoa_01, int32_t *tdoa_02)
{
    *tdoa_01 = compute_tdoa(h0, h1, length);
    *tdoa_02 = compute_tdoa(h0, h2, length);
}
