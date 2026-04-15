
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
