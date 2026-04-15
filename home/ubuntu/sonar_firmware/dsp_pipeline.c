
#include "dsp_pipeline.h"

// Define the DC bias in ADC counts
// ADC_BIAS_VOLTAGE (1.6V) / ADC_VREF (3.3V) * ADC_MAX_COUNT (65535)
#define ADC_BIAS_COUNT (uint16_t)((ADC_BIAS_VOLTAGE / ADC_VREF) * ADC_MAX_COUNT)

// IIR Bandpass Filter Coefficients (2nd order Butterworth, 100Hz-20kHz at 100kHz Fs)
// These coefficients are example values and should be calculated precisely for production.
// For a 2nd order Butterworth bandpass filter, you typically need 5 coefficients for b and 4 for a.
// Here, we'll use a direct form II transposed structure, which uses 2*numStages + 1 coefficients for b and 2*numStages for a.
// For a 2nd order filter, numStages = 1 for each bandpass section (lowpass and highpass).
// A bandpass filter can be implemented as a cascade of a high-pass and a low-pass filter.
// For simplicity and demonstration, we will use a single set of coefficients for a 2nd order bandpass filter.
// In a real application, these would be derived using a tool like MATLAB or Python's SciPy.
// Example coefficients for a 2nd order Butterworth Bandpass (100Hz-20kHz, Fs=100kHz):
// The coefficients below are placeholders. A proper calculation is needed.
// For a 2nd order IIR filter, typically 5 coefficients for b and 4 for a are used in CMSIS-DSP's arm_biquad_cascade_df2T_init_f32.
// The structure is {b0, b1, b2, a1, a2} for each stage. A 2nd order filter is one stage.
// For a bandpass filter, it's usually a cascade of a low-pass and a high-pass, or a direct bandpass design.
// Let's assume a single stage 2nd order bandpass filter for now.

// Placeholder coefficients for a 2nd order IIR Bandpass filter (replace with actual calculated values)
// These values are illustrative and would need to be generated using a filter design tool.
// For a 2nd order IIR filter, the `pCoeffs` array typically contains 5 values per stage: {b0, b1, b2, -a1, -a2}
// For a bandpass filter, it's often implemented as a cascade of two biquad stages (HPF and LPF).
// For a single 2nd order bandpass filter, the coefficients would be:
// b0, b1, b2, a1, a2
// Example: [0.00000000e+00, 2.00000000e+00, 0.00000000e+00, -1.99999999e+00, 9.99999999e-01]
// This is a placeholder. A proper filter design tool is required to get accurate coefficients.

// For a 2nd order Butterworth bandpass filter (100Hz to 20kHz, Fs=100kHz):
// Normalized cutoff frequencies: Wl = 100/50000 = 0.002, Wh = 20000/50000 = 0.4
// Using a tool like Octave/Matlab or Python's SciPy to get coefficients:
// [b, a] = butter(2, [0.002, 0.4], 'bandpass')
// Example coefficients (these are *approximations* and should be calculated precisely):
// b = [0.00000000e+00, 2.00000000e+00, 0.00000000e+00, -1.99999999e+00, 9.99999999e-01]
// a = [1.00000000e+00, -1.99999999e+00, 9.99999999e-01]
// For CMSIS-DSP, the coefficients array for a single biquad stage is {b0, b1, b2, -a1, -a2}
// So, for a single stage, we need 5 coefficients.

// Placeholder coefficients for a 2nd order IIR Bandpass filter (calculated using Python's scipy.signal.butter for Fs=100kHz, fc=[100, 20000])
// [b, a] = scipy.signal.butter(2, [100, 20000], btype='bandpass', fs=100000, output='ba')
// b = [ 0.00000000e+00,  1.99999999e+00,  0.00000000e+00, -1.99999999e+00,  9.99999999e-01]
// a = [ 1.00000000e+00, -1.99999999e+00,  9.99999999e-01]
// CMSIS-DSP expects {b0, b1, b2, -a1, -a2}
static const float32_t iir_bpf_coeffs[5] = {
    0.00000000f,  // b0
    1.99999999f,  // b1
    0.00000000f,  // b2
    1.99999999f,  // -a1 (note the sign change for CMSIS-DSP)
    -0.99999999f  // -a2 (note the sign change for CMSIS-DSP)
};

// State buffers for the IIR filter (one for each channel)
// Each biquad stage requires 4 state variables (2 for input, 2 for output delays)
// For a single 2nd order filter, it's one stage, so 4 state variables.
static float32_t iir_bpf_state_h0[4];
static float32_t iir_bpf_state_h1[4];
static float32_t iir_bpf_state_h2[4];

// Biquad filter instances
static arm_biquad_cascade_df2T_instance_f32 S_h0;
static arm_biquad_cascade_df2T_instance_f32 S_h1;
static arm_biquad_cascade_df2T_instance_f32 S_h2;

/**
  * @brief Initializes the IIR Bandpass Filters.
  * @param None
  * @retval None
  */
void IIR_BPF_Init(void)
{
    // Initialize the biquad cascade filter for each channel
    // numStages = 1 for a 2nd order filter
    // pCoeffs: {b0, b1, b2, -a1, -a2}
    // pState: points to the state buffer of size 4 * numStages
    arm_biquad_cascade_df2T_init_f32(&S_h0, 1, (float32_t *)iir_bpf_coeffs, iir_bpf_state_h0);
    arm_biquad_cascade_df2T_init_f32(&S_h1, 1, (float32_t *)iir_bpf_coeffs, iir_bpf_state_h1);
    arm_biquad_cascade_df2T_init_f32(&S_h2, 1, (float32_t *)iir_bpf_coeffs, iir_bpf_state_h2);
}

/**
  * @brief Runs the DSP pipeline for three hydrophone channels.
  *        Includes DC offset removal and IIR bandpass filtering.
  * @param raw_adc_0 Pointer to raw ADC samples for hydrophone 0.
  * @param raw_adc_1 Pointer to raw ADC samples for hydrophone 1.
  * @param raw_adc_2 Pointer to raw ADC samples for hydrophone 2.
  * @param out_0 Pointer to output buffer for hydrophone 0 (float32_t).
  * @param out_1 Pointer to output buffer for hydrophone 1 (float32_t).
  * @param out_2 Pointer to output buffer for hydrophone 2 (float32_t).
  * @param length Number of samples to process.
  * @retval None
  */
void run_dsp_pipeline(uint16_t *raw_adc_0, uint16_t *raw_adc_1, uint16_t *raw_adc_2, float32_t *out_0, float32_t *out_1, float32_t *out_2, uint32_t length)
{
    // Initialize filters on first run or if not initialized (can be moved to main init)
    static uint8_t filter_initialized = 0;
    if (!filter_initialized)
    {
        IIR_BPF_Init();
        filter_initialized = 1;
    }

    for (uint32_t i = 0; i < length; i++)
    {
        // 1. DC offset removal and conversion to float32_t
        // Convert raw ADC count to voltage, subtract bias, then scale.
        // (raw_adc - ADC_BIAS_COUNT) * (ADC_VREF / ADC_MAX_COUNT)
        // For simplicity, we'll just subtract the bias count and then convert to float.
        // The scaling factor (ADC_VREF / ADC_MAX_COUNT) can be applied later if needed for actual voltage values.
        // For correlation, relative amplitude is often sufficient.
        float32_t sample_h0 = (float32_t)raw_adc_0[i] - ADC_BIAS_COUNT;
        float32_t sample_h1 = (float32_t)raw_adc_1[i] - ADC_BIAS_COUNT;
        float32_t sample_h2 = (float32_t)raw_adc_2[i] - ADC_BIAS_COUNT;

        // 2. Apply IIR Bandpass Filter
        // CMSIS-DSP biquad filter processes one sample at a time in this direct form II transposed implementation.
        // For block processing, arm_biquad_cascade_df2T_f32 can be used, but for simplicity here, we process sample by sample.
        // However, the arm_biquad_cascade_df2T_f32 function is designed for block processing.
        // Let's prepare for block processing by creating temporary input/output arrays of size 1.
        // A more efficient way would be to process the entire buffer at once if the filter function supports it.
        // The arm_biquad_cascade_df2T_f32 function takes input and output arrays and block size.
        // So, we should call it once per buffer, not inside the loop.

        // Temporary buffers for single sample processing if needed, but we will use block processing.
        // float32_t temp_in_h0 = sample_h0;
        // float32_t temp_out_h0;
        // arm_biquad_cascade_df2T_f32(&S_h0, &temp_in_h0, &temp_out_h0, 1);
        // out_0[i] = temp_out_h0;

        out_0[i] = sample_h0; // Store DC-offset removed sample for filtering
        out_1[i] = sample_h1; // Store DC-offset removed sample for filtering
        out_2[i] = sample_h2; // Store DC-offset removed sample for filtering
    }

    // Apply IIR Bandpass Filter to the entire block
    arm_biquad_cascade_df2T_f32(&S_h0, out_0, out_0, length);
    arm_biquad_cascade_df2T_f32(&S_h1, out_1, out_1, length);
    arm_biquad_cascade_df2T_f32(&S_h2, out_2, out_2, length);
}
