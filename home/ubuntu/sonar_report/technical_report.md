# Passive Sonar Detection System: STM32H7 Firmware and Technical Report

## Author: Manus AI

---


# Passive Sonar Detection System: STM32H7 Firmware and Technical Report

## 1. Project Overview

This project details the design and implementation of a passive sonar detection system utilizing an STM32H7 microcontroller. The system is engineered to detect and localize underwater acoustic sources by processing signals from three hydrophones. The core functionality involves acquiring analog acoustic data, performing real-time digital signal processing (DSP) to compute Time Difference of Arrival (TDOA) between hydrophone pairs, and subsequently employing multilateration algorithms to estimate the two-dimensional or three-dimensional position of the acoustic source. This report covers the complete firmware development for the STM32H7, leveraging its high-performance ADC, DMA capabilities, and the CMSIS-DSP library for efficient algorithm execution. A comprehensive technical report accompanies the firmware, documenting the system architecture, hardware-software interface, algorithmic principles, and anticipated performance characteristics.

## 2. Simulation Parameters (Python Reference)

The STM32H7 firmware implementation draws heavily from established principles and a conceptual Python simulation, particularly from the `vortex-acoustics` project, for its core algorithms. The key parameters and methodologies ported from such simulations to the embedded environment are summarized below.

The system relies on a constant sound speed of 1480.0 m/s, which is typical for underwater acoustics in freshwater at moderate temperatures. This value is critical for converting Time Difference of Arrival (TDOA) from time units to distance differences. The relative positions of the three hydrophones are defined in a triangular configuration, providing a basis for 2D localization and limited 3D estimation. Hydrophone 0 (H0) is located at the origin (0.0m, 0.0m, 0.0m). Hydrophone 1 (H1) is positioned at (0.5m, 0.0m, 0.0m) along the X-axis, and Hydrophone 2 (H2) is positioned at (0.0m, 0.5m, 0.0m) along the Y-axis.

A consistent sampling rate of 100 kHz per channel is maintained. This frequency dictates the temporal resolution of the acquired signals and directly impacts the accuracy of TDOA estimation and the design of digital filters. The method for computing TDOA is based on cross-correlation, conceptually equivalent to `scipy.signal.correlate` in Python. The firmware utilizes the `arm_correlate_f32()` function from the CMSIS-DSP library to efficiently compute the cross-correlation between signal pairs, followed by `arm_max_f32()` to identify the peak, which corresponds to the time lag.

The multilateration algorithm employs a Least Squares approach, mirroring the matrix formulation used in the Python simulation. The core of this involves constructing a system of linear equations represented by matrices A and B, where the solution vector X (containing the source's coordinates) is derived using the formula: X = (A^T * A)^-1 * A^T * B. This method allows for robust position estimation even with noisy TDOA measurements.

| Parameter | Value / Description |
| :--- | :--- |
| Sound Speed | 1480.0 m/s |
| Hydrophone 0 Position | (0.0m, 0.0m, 0.0m) |
| Hydrophone 1 Position | (0.5m, 0.0m, 0.0m) |
| Hydrophone 2 Position | (0.0m, 0.5m, 0.0m) |
| Sampling Frequency | 100 kHz |
| Cross-correlation Method | CMSIS-DSP `arm_correlate_f32()` and `arm_max_f32()` |
| Multilateration Formulation | Least Squares: X = (A^T * A)^-1 * A^T * B |

## 3. System I/O Mapping

The efficient operation of the passive sonar detection system relies on a precise mapping of analog and digital I/O resources on the STM32H7 microcontroller. This section details the assignments for Analog-to-Digital Converters (ADCs), Direct Memory Access (DMA) streams, Universal Asynchronous Receiver-Transmitter (UART) for debugging, and Timer (TIM) for ADC triggering. These configurations ensure synchronized data acquisition and reliable communication within the embedded system.

| Peripheral | Assignment | Description |
| :--- | :--- | :--- |
| **ADC Channels** | | |
| Hydrophone 0 | ADC1_IN0 (GPIOA Pin 0) | Analog input for the first hydrophone signal. |
| Hydrophone 1 | ADC2_IN1 (GPIOA Pin 1) | Analog input for the second hydrophone signal. |
| Hydrophone 2 | ADC3_IN2 (GPIOA Pin 2) | Analog input for the third hydrophone signal. |
| **DMA Streams** | | |
| ADC1 DMA | DMA1_Stream0 (DMA_REQUEST_ADC1) | Transfers data from ADC1 to `adc_buffer_h0`. |
| ADC2 DMA | DMA1_Stream1 (DMA_REQUEST_ADC2) | Transfers data from ADC2 to `adc_buffer_h1`. |
| ADC3 DMA | DMA2_Stream0 (DMA_REQUEST_ADC3) | Transfers data from ADC3 to `adc_buffer_h2`. |
| **UART Debug** | | |
| UART4 TX/RX | GPIOD Pin 0 (TX), GPIOD Pin 1 (RX) | Used for transmitting debug information, including estimated source position. |
| **Timer Trigger** | | |
| TIM2 TRGO | TIM2 (Update Event) | Provides a synchronized trigger signal for all three ADCs at 100 kHz. |

## 4. Hardware Implementation

The passive sonar detection system relies on a robust hardware implementation to accurately acquire and condition acoustic signals before digital processing by the STM32H7 microcontroller. The analog front-end chain is crucial for transforming the subtle hydrophone signals into a format suitable for high-resolution Analog-to-Digital Conversion (ADC).

### Analog Front-End Chain

Each of the three hydrophones is connected to an independent analog signal conditioning chain, designed to amplify, filter, and prepare the signal for the STM32H7's unipolar ADC. This chain consists of three primary stages:

1.  **AD620 Instrumentation Amplifier**: The initial stage employs an Analog Devices AD620 instrumentation amplifier. This component is selected for its high common-mode rejection ratio (CMRR), low noise, and precise gain capabilities, which are essential for amplifying the very low-level signals typically generated by hydrophones. The AD620 is configured with a DC bias of 1.6V (Vref). This bias is critical because the STM32H7's ADC operates on a +3.3V supply and is unipolar, meaning it can only measure positive voltages. By biasing the signal at 1.6V, the amplifier ensures that the bipolar acoustic signals from the hydrophone are shifted into the positive voltage range (0V to 3.3V) of the ADC, allowing for full dynamic range utilization without clipping.

2.  **Band-Pass Filter (BPF)**: Following amplification, the signal passes through an analog Band-Pass Filter (BPF) designed to pass frequencies between 100 Hz and 20 kHz. This filter serves to remove unwanted low-frequency noise (e.g., ocean currents, platform vibrations) and high-frequency noise (e.g., electronic interference, cavitation noise outside the band of interest). This pre-filtering improves the signal-to-noise ratio (SNR) for the subsequent digital processing stages.

3.  **4th-Order Sallen-Key Anti-Aliasing Filter**: The final analog stage is a 4th-order Sallen-Key anti-aliasing filter, implemented using a TL072 operational amplifier. This filter is a low-pass filter with a cutoff frequency slightly above 20 kHz. Its primary purpose is to strictly limit the bandwidth of the analog signal to half of the ADC's sampling rate (Nyquist frequency). With a target sampling rate of 100 kHz, the Nyquist frequency is 50 kHz. However, to prevent aliasing of significant energy within the 20 kHz band of interest, a sharper cutoff closer to 20 kHz is employed. The Sallen-Key topology offers a good balance of performance and component count for active filter designs.

### Role of Vref = 1.6V DC Bias

As mentioned, the STM32H7's Analog-to-Digital Converter (ADC) is unipolar and operates within a 0V to 3.3V range. Hydrophones typically produce AC signals that swing both positive and negative. To accommodate these bipolar signals within the unipolar ADC input, a 1.6V DC bias is introduced at the instrumentation amplifier stage. This effectively shifts the entire signal range upwards, centering the acoustic signal around 1.6V. In the firmware, this 1.6V bias, once converted to its equivalent ADC count, is subtracted from the raw ADC samples during the initial DSP pipeline stage (DC offset removal). This process restores the signal to a zero-centered (AC-coupled equivalent) representation in the digital domain, making it suitable for subsequent DSP operations like cross-correlation.

### Power Supply Considerations

The system requires careful power supply management to ensure stable and low-noise operation. The STM32H7 microcontroller operates on a +3.3V supply. The analog front-end components, such as the AD620 and TL072 op-amps, typically require dual-rail power supplies (e.g., +/- 5V or +/- 12V) for optimal performance, especially for handling bipolar signals. However, if the entire system is constrained to a single +3.3V supply, virtual ground techniques or specialized single-supply op-amps would be necessary. For this design, it is assumed that the analog front-end is powered by a clean, decoupled power supply (e.g., +/- 5V or a single +5V with a virtual ground for the op-amps) to provide sufficient headroom and linearity for the analog stages. Proper decoupling capacitors are essential at the power pins of all active components to minimize noise and ensure stable operation. The 3.3V logic supply for the STM32H7 should also be well-regulated and filtered to prevent digital noise from coupling into the analog measurements.

## 5. Algorithm Description

The core of the passive sonar detection system relies on two fundamental digital signal processing algorithms: **cross-correlation** for Time Difference of Arrival (TDOA) estimation and **multilateration** for acoustic source localization. This section provides a detailed mathematical explanation of these algorithms and discusses the hyperparameters that influence their accuracy.

### Cross-Correlation for TDOA Estimation

**Definition**: Cross-correlation is a measure of similarity of two series as a function of the displacement of one relative to the other. In the context of passive sonar, it is used to determine the time delay between a signal received at a reference hydrophone and the same signal received at another hydrophone. This time delay is the TDOA.

For two discrete-time signals, $x[n]$ (reference signal) and $y[n]$ (other signal), both of length $N$, their cross-correlation $r_{xy}[k]$ is defined as:

$$r_{xy}[k] = \sum_{m=0}^{N-1-|k|} x[m] y[m+k]$$

where $k$ is the lag, ranging from $-(N-1)$ to $(N-1)$.

**Lag Extraction and TDOA Mapping**: The TDOA between the two signals is determined by finding the lag $k_{max}$ at which the cross-correlation function $r_{xy}[k]$ reaches its maximum absolute value. This $k_{max}$ represents the number of samples by which the `sig_other` signal is delayed or advanced relative to `sig_ref`.

In the firmware, the `arm_correlate_f32()` function from the CMSIS-DSP library computes the cross-correlation. This function produces an output array of length $(2N-1)$. The index corresponding to zero lag in this output array is typically at position $(N-1)$. Therefore, if the maximum correlation value is found at `maxIndex`, the actual lag in samples is calculated as:

$$\text{TDOA}_{\text{samples}} = \text{maxIndex} - (N-1)$$

This signed integer value indicates the TDOA in samples. A positive value means `sig_other` arrived later than `sig_ref`, and a negative value means it arrived earlier. To convert this TDOA from samples to seconds, it is divided by the sampling frequency ($F_s$):

$$\text{TDOA}_{\text{seconds}} = \frac{\text{TDOA}_{\text{samples}}}{F_s}$$

### Multilateration for Position Estimation

**Definition**: Multilateration is a technique used to locate an object by precisely measuring the difference in arrival times of a signal from the object to multiple receivers. Given the TDOAs between pairs of hydrophones, the algorithm determines the most probable source location that is consistent with these time differences.

For a system with three hydrophones (H0, H1, H2) and an unknown source position $(x, y, z)$, we can form equations based on the differences in distances from the source to each hydrophone. Let $R_0, R_1, R_2$ be the distances from the source to H0, H1, and H2, respectively. The TDOAs relate to these distances as:

$$R_1 - R_0 = \text{TDOA}_{01} \cdot c$$
$$R_2 - R_0 = \text{TDOA}_{02} \cdot c$$

where $c$ is the speed of sound. Squaring these equations and rearranging them leads to a system of linear equations. The general form for a TDOA equation involving a reference sensor (H0 at $(x_0, y_0, z_0)$) and another sensor (Hi at $(x_i, y_i, z_i)$) is:

$$2x(x_i - x_0) + 2y(y_i - y_0) + 2z(z_i - z_0) + 2R_0 (\text{TDOA}_i \cdot c) = (x_i^2 + y_i^2 + z_i^2) - (x_0^2 + y_0^2 + z_0^2) - (\text{TDOA}_i \cdot c)^2$$

Assuming H0 is at the origin $(0,0,0)$, the equation simplifies to:

$$2x x_i + 2y y_i + 2z z_i + 2R_0 (\text{TDOA}_i \cdot c) = (x_i^2 + y_i^2 + z_i^2) - (\text{TDOA}_i \cdot c)^2$$

This can be expressed in a matrix form $A \cdot \mathbf{X} = \mathbf{B}$, where $\mathbf{X} = [x, y, z, R_0]^T$ is the vector of unknown source coordinates and the distance to the reference hydrophone. For two TDOA measurements (H0-H1 and H0-H2), the matrices are constructed as follows:

**Matrix A (2x4)**:

$$A = \begin{bmatrix}
2x_1 & 2y_1 & 2z_1 & 2(\text{TDOA}_{01} \cdot c) \\
2x_2 & 2y_2 & 2z_2 & 2(\text{TDOA}_{02} \cdot c)
\end{bmatrix}$$

**Vector B (2x1)**:

$$\mathbf{B} = \begin{bmatrix}
(x_1^2 + y_1^2 + z_1^2) - (\text{TDOA}_{01} \cdot c)^2 \\
(x_2^2 + y_2^2 + z_2^2) - (\text{TDOA}_{02} \cdot c)^2
\end{bmatrix}$$

**Least Squares Solution**: Since the system is typically overdetermined or noisy, a Least Squares approach is used to find the best fit for $\mathbf{X}$. The solution is given by:

$$\mathbf{X} = (A^T A)^{-1} A^T \mathbf{B}$$

where $A^T$ is the transpose of $A$, and $(A^T A)^{-1}$ is the inverse of the product $A^T A$. The CMSIS-DSP library functions `arm_mat_trans_f32`, `arm_mat_mult_f32`, and `arm_mat_inverse_f32` are used to perform these matrix operations efficiently.

**Output Representation**: The resulting vector $\mathbf{X}$ contains the estimated coordinates of the acoustic source $(x, y, z)$ and the estimated distance from the source to the reference hydrophone $R_0$. The function `calculate_position` extracts $x$, $y$, and $z$ to provide the final estimated position.

### Hyperparameters Affecting Algorithm Accuracy

Several hyperparameters significantly influence the accuracy of the TDOA and multilateration algorithms:

-   **Sound Speed ($c$)**: An accurate value for the speed of sound in the medium (water) is paramount. Variations due to temperature, salinity, and pressure can lead to errors in distance calculations and, consequently, in position estimates.

-   **Hydrophone Spacing/Geometry**: The physical arrangement and distances between hydrophones directly impact the system's localization capabilities. A wider baseline generally improves accuracy but can also introduce ambiguity. The current geometry (H0 at origin, H1 at 0.5m on X, H2 at 0.5m on Y) is a basic configuration for 2D localization, with limited 3D resolution.

-   **Sampling Rate ($F_s$)**: A higher sampling rate provides finer temporal resolution, leading to more precise TDOA estimates in samples. This directly translates to better spatial resolution in localization. The 100 kHz sampling rate offers a good balance between resolution and computational load.

-   **Sample Length ($N$)**: The number of samples used for cross-correlation (e.g., 1024 samples) affects the statistical reliability of the correlation peak. Longer sample lengths generally provide more robust TDOA estimates by averaging out noise, but they also increase computational requirements and latency.

-   **Signal-to-Noise Ratio (SNR)**: The quality of the input signals is critical. High noise levels can obscure the true correlation peak, leading to erroneous TDOA estimates and significant position errors. The analog front-end and digital filtering stages are designed to maximize SNR.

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

## 7. Expected Results and Analysis

This section provides an analysis of the expected performance of the passive sonar detection system, contrasting it with ideal simulated conditions. It also discusses the inherent limitations of a three-hydrophone configuration for three-dimensional localization and offers recommendations for future improvements.

### Performance Comparison: Simulation vs. Hardware

While theoretical simulations often assume perfect conditions, real-world hardware implementations introduce various sources of error that impact accuracy. The table below compares the expected TDOA and position accuracy between a purely simulated environment and the proposed STM32H7-based hardware system.

| Metric | Simulated Accuracy (Ideal) | Expected Hardware Accuracy (Real-world) | Factors Contributing to Hardware Degradation |
| :--- | :--- | :--- | :--- |
| **TDOA Accuracy** | Sub-sample resolution (e.g., via interpolation) | Limited to 1 sample (10 µs at 100 kHz) | ADC quantization noise, sampling jitter, analog front-end noise, environmental noise, filter imperfections, clock stability. |
| **Position Error (2D)** | Millimeter to centimeter level | Decimeter to meter level (depending on SNR and source distance) | Accumulation of TDOA errors, inaccuracies in hydrophone placement, variations in sound speed, environmental multipath effects. |
| **Position Error (3D)** | Millimeter to centimeter level (with 4+ hydrophones) | Ambiguous or significantly higher error (with 3 hydrophones) | Fundamental geometric ambiguity with only three sensors for 3D, compounded by TDOA errors. |

In an ideal simulation, TDOA can often be estimated with sub-sample precision through techniques like parabolic interpolation of the cross-correlation peak. However, in a hardware implementation using `arm_max_f32()`, the TDOA resolution is fundamentally limited to the sampling period, which is 10 microseconds at a 100 kHz sampling rate. This discrete resolution directly impacts the precision of distance difference calculations. Consequently, the position error in hardware is expected to be significantly higher than in a noise-free simulation, escalating from millimeter to centimeter levels in simulation to decimeter to meter levels in practical scenarios, especially as the distance to the acoustic source increases or the Signal-to-Noise Ratio (SNR) decreases.

### Known Limitations of a 3-Hydrophone System for 3D Localization

A system employing only three hydrophones presents a fundamental limitation for unambiguous three-dimensional (3D) source localization. While three TDOA measurements (derived from three hydrophone pairs, e.g., H0-H1, H0-H2, H1-H2) are sufficient to uniquely determine a source's position in a two-dimensional plane, they typically yield an ambiguous solution in 3D space. Specifically, for any given set of three TDOA values, there are generally two possible source locations that satisfy the equations, forming a mirror image across the plane defined by the hydrophones. Without additional information or a fourth hydrophone, the system cannot distinguish between these two ambiguous solutions. This means that while the system can provide a 3D estimate, its accuracy and certainty in the Z-axis (depth) will be inherently compromised, often requiring external constraints or prior knowledge about the source's approximate depth or direction.

### Recommendations for Improvement

To enhance the performance, accuracy, and robustness of the passive sonar detection system, the following improvements are recommended:

1.  **Addition of a Fourth Hydrophone**: The most significant improvement for 3D localization would be to incorporate a fourth hydrophone. A minimum of four non-coplanar hydrophones is required to uniquely determine a 3D position without ambiguity. This would provide an additional TDOA measurement, allowing for a more robust and unambiguous solution to the multilateration equations.

2.  **Calibration Routines**: Implement automated or semi-automated calibration routines for:
    -   **Hydrophone Positions**: Precisely measure and calibrate the exact physical coordinates of each hydrophone. Small errors in assumed geometry can lead to large errors in localization.
    -   **Sound Speed**: Incorporate sensors (e.g., temperature, salinity, pressure) to dynamically estimate the speed of sound in water, as it varies significantly with environmental conditions. This would allow for real-time adjustment of the `SOUND_SPEED` parameter.

3.  **Advanced DSP Techniques**: Explore more sophisticated cross-correlation methods, such as Generalized Cross-Correlation with Phase Transform (GCC-PHAT). GCC-PHAT is known for its robustness in noisy environments and its ability to provide sharper correlation peaks, potentially leading to more accurate TDOA estimates.

4.  **Adaptive Filtering**: Implement adaptive noise cancellation techniques or more advanced digital filters that can dynamically adjust to changing noise characteristics in the underwater environment, further improving the SNR of the processed signals.

5.  **Higher Resolution TDOA Estimation**: Investigate sub-sample TDOA estimation techniques in the digital domain, such as interpolation of the cross-correlation function (e.g., parabolic or spline interpolation), to overcome the 1-sample resolution limit of `arm_max_f32()`.

6.  **Error Covariance and Filtering**: Integrate an Extended Kalman Filter (EKF) or Unscented Kalman Filter (UKF) to track the source position. These filters can combine noisy measurements with a dynamic model of the source's movement to provide a more stable and accurate position estimate, along with an estimate of the localization uncertainty.

7.  **Hardware Upgrades**: Consider ADCs with higher effective number of bits (ENOB) and lower noise floors, or higher sampling rates if computational resources allow, to capture more signal detail and reduce quantization noise.
