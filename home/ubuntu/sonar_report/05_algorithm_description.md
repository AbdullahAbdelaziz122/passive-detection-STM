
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
