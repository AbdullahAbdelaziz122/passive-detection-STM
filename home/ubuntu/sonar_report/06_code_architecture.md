
## 6. Code Architecture

The STM32H7 firmware for the passive sonar detection system is structured into several modular C code files, each responsible for a specific aspect of the system's functionality. This modular approach enhances readability, maintainability, and reusability. The overall architecture is designed around an interrupt-driven data acquisition pipeline, where raw ADC samples are continuously collected via DMA and then processed through a series of DSP stages to yield the final position estimate.

### Firmware Module Structure

The firmware is organized into the following C and header file pairs:

-   **`parameters.h`**: This header file serves as a central repository for all system-wide constants. It defines critical parameters such as the speed of sound, sampling frequency, buffer lengths, ADC characteristics (Vref, bias, resolution), and the precise geometric positions of the hydrophones. Centralizing these parameters simplifies configuration and ensures consistency across all modules.

-   **`adc_config.h` / `adc_config.c`**: This module is responsible for the low-level configuration and initialization of the STM32H7's Analog-to-Digital Converters (ADC1, ADC2, ADC3), their associated Direct Memory Access (DMA) streams, and the Timer (TIM2) used to trigger ADC conversions. It sets up the ADCs for 16-bit resolution, independent operation, and external triggering, ensuring that all three channels sample simultaneously at the desired 100 kHz rate. The DMA is configured in circular mode to continuously fill the sample buffers without CPU intervention.

-   **`dsp_pipeline.h` / `dsp_pipeline.c`**: This module encapsulates the initial digital signal processing steps applied to the raw ADC data. Its primary functions include DC offset removal (subtracting the 1.6V bias introduced in the analog front-end) and applying a digital IIR bandpass filter. The `run_dsp_pipeline` function takes raw ADC samples, converts them to `float32_t`, removes the DC bias, and then filters them using CMSIS-DSP's biquad cascade filter functions. This prepares the signals for subsequent correlation analysis.

-   **`cross_correlation.h` / `cross_correlation.c`**: This is the core DSP module for Time Difference of Arrival (TDOA) estimation. It implements the `compute_tdoa` function, which utilizes the `arm_correlate_f32()` function from the CMSIS-DSP library to calculate the cross-correlation between two input signals. It then identifies the peak of the correlation function using `arm_max_f32()` to extract the lag, representing the TDOA in samples. The `compute_all_tdoa` function orchestrates the TDOA calculation for the H0-H1 and H0-H2 hydrophone pairs.

-   **`multilateration.h` / `multilateration.c`**: This module is responsible for the final stage of source localization: multilateration. It implements the `calculate_position` function, which takes the TDOA values (in samples) as input. It converts these TDOAs into range differences and then constructs the A and B matrices for the Least Squares solver. Leveraging CMSIS-DSP matrix functions (`arm_mat_trans_f32`, `arm_mat_mult_f32`, `arm_mat_inverse_f32`), it computes the inverse of $(A^T A)$ and solves for the source's 3D coordinates $(x, y, z)$.

-   **`main.c`**: This is the main entry point of the firmware. It handles the overall system initialization, including HAL, system clock, GPIOs, DMA, ADCs, Timer, and UART. It starts the continuous ADC conversions via DMA and the timer trigger. The main loop continuously monitors flags set by DMA transfer complete interrupts. Upon detection of a half-complete or full-complete DMA transfer, it triggers the DSP pipeline, TDOA calculation, and multilateration, finally printing the estimated position over UART.

### Data Flow and Interrupt-Driven Pipeline

The system operates on a continuous, interrupt-driven data flow model:

1.  **Analog Signal Acquisition**: Three hydrophones capture acoustic signals, which are then conditioned by the analog front-end (AD620, BPF, Anti-aliasing filter). The conditioned analog signals are fed into three separate ADC channels on the STM32H7.

2.  **ADC Conversion and DMA Transfer**: The ADCs are triggered simultaneously by TIM2 at a rate of 100 kHz. Each ADC converts its analog input into a 16-bit digital sample. These samples are then automatically transferred to dedicated triple buffers in RAM (e.g., `adc_buffer_h0`, `adc_buffer_h1`, `adc_buffer_h2`) by their respective DMA streams. The DMA is configured in circular mode, meaning it continuously fills the buffer, wrapping around to the beginning once the end is reached.

3.  **DMA Interrupts and DSP Triggering**: The DMA streams are configured to generate interrupts upon reaching half of their buffer capacity (half-complete) and upon filling the entire buffer (full-complete). These interrupts set `dma_half_cplt_flag` or `dma_full_cplt_flag` in `main.c`.

4.  **DSP Pipeline Execution**: The `main` loop continuously checks these flags. When a flag is set, it indicates that a block of `SAMPLE_LENGTH` new samples is available for processing. The `main` function then calls `run_dsp_pipeline` with the appropriate segment of the raw ADC buffer (either the first or second half). The `run_dsp_pipeline` function performs:
    -   **DC Offset Removal**: Converts `uint16_t` raw ADC counts to `float32_t` and subtracts the software-defined DC bias.
    -   **Digital Bandpass Filtering**: Applies the IIR bandpass filter using CMSIS-DSP functions to the `float32_t` samples.

5.  **TDOA Calculation**: The filtered `float32_t` signals are then passed to `compute_all_tdoa` in the `cross_correlation` module. This function calculates the TDOA in samples for the H0-H1 and H0-H2 pairs using cross-correlation.

6.  **Multilateration and Position Estimation**: The calculated TDOA values are fed into the `calculate_position` function in the `multilateration` module. This function performs the Least Squares multilateration to estimate the 3D coordinates $(x, y, z)$ of the acoustic source.

7.  **Output and Debugging**: The estimated $(x, y, z)$ coordinates are formatted into a string and transmitted over UART4 for debugging and external monitoring. This completes one cycle of the processing pipeline, and the system continues to acquire and process the next block of samples.

This architecture ensures a continuous, real-time processing flow, minimizing latency between data acquisition and position estimation, which is critical for dynamic sonar applications.
