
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
