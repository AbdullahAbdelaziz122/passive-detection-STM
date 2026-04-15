
#include "multilateration.h"

// Hydrophone positions from parameters.h
// H0: (H0_X, H0_Y, H0_Z) = (0.0f, 0.0f, 0.0f)
// H1: (H1_X, H1_Y, H1_Z) = (0.5f, 0.0f, 0.0f)
// H2: (H2_X, H2_Y, H2_Z) = (0.0f, 0.5f, 0.0f)

/**
  * @brief Calculates the 2D/3D position of the acoustic source using multilateration.
  *        Implements a Least Squares solver based on TDOA measurements.
  * @param tdoa_01 TDOA between Hydrophone 0 and Hydrophone 1 (in samples).
  * @param tdoa_02 TDOA between Hydrophone 0 and Hydrophone 2 (in samples).
  * @param x_out Pointer to store the estimated X coordinate.
  * @param y_out Pointer to store the estimated Y coordinate.
  * @param z_out Pointer to store the estimated Z coordinate.
  * @retval None
  */
void calculate_position(int32_t tdoa_01, int32_t tdoa_02, float32_t *x_out, float32_t *y_out, float32_t *z_out)
{
    // Convert TDOA from samples to seconds
    float32_t t1 = (float32_t)tdoa_01 / SAMPLING_FREQ;
    float32_t t2 = (float32_t)tdoa_02 / SAMPLING_FREQ;

    // Calculate range differences (R_i - R_0)
    float32_t d1 = t1 * SOUND_SPEED;
    float32_t d2 = t2 * SOUND_SPEED;

    // Define hydrophone positions relative to H0 (origin)
    // H0 is at (0,0,0)
    float32_t h1_x = H1_X - H0_X; // 0.5
    float32_t h1_y = H1_Y - H0_Y; // 0.0
    float32_t h1_z = H1_Z - H0_Z; // 0.0

    float32_t h2_x = H2_X - H0_X; // 0.0
    float32_t h2_y = H2_Y - H0_Y; // 0.5
    float32_t h2_z = H2_Z - H0_Z; // 0.0

    // Squared distances from H0 to H1, H2
    float32_t R1_sq = h1_x*h1_x + h1_y*h1_y + h1_z*h1_z;
    float32_t R2_sq = h2_x*h2_x + h2_y*h2_y + h2_z*h2_z;

    // Construct the A matrix (2x4 for 3 hydrophones, 3D position + R0)
    // The equation is: 2x*xi + 2y*yi + 2z*zi + 2*R0*t_i*c = xi^2 + yi^2 + zi^2 - (t_i*c)^2
    // Rearranging to solve for [x, y, z, R0]:
    // [2*xi, 2*yi, 2*zi, 2*t_i*c] * [x, y, z, R0]^T = xi^2 + yi^2 + zi^2 - (t_i*c)^2
    // For H1:
    // [2*h1_x, 2*h1_y, 2*h1_z, 2*d1] * [x, y, z, R0]^T = R1_sq - d1*d1
    // For H2:
    // [2*h2_x, 2*h2_y, 2*h2_z, 2*d2] * [x, y, z, R0]^T = R2_sq - d2*d2

    // Matrix A (2 rows, 4 columns) for [x, y, z, R0]
    // A = [ 2*h1_x, 2*h1_y, 2*h1_z, 2*d1;
    //       2*h2_x, 2*h2_y, 2*h2_z, 2*d2 ]
    float32_t A_data[2 * 4] = {
        2.0f * h1_x, 2.0f * h1_y, 2.0f * h1_z, 2.0f * d1,
        2.0f * h2_x, 2.0f * h2_y, 2.0f * h2_z, 2.0f * d2
    };
    arm_matrix_instance_f32 A;
    arm_mat_init_f32(&A, 2, 4, A_data);

    // Vector B (2 rows, 1 column)
    // B = [ R1_sq - d1*d1;
    //       R2_sq - d2*d2 ]
    float32_t B_data[2 * 1] = {
        R1_sq - (d1 * d1),
        R2_sq - (d2 * d2)
    };
    arm_matrix_instance_f32 B;
    arm_mat_init_f32(&B, 2, 1, B_data);

    // Least Squares Solution: X = (A^T * A)^-1 * A^T * B
    // A^T (4x2)
    float32_t AT_data[4 * 2];
    arm_matrix_instance_f32 AT;
    arm_mat_init_f32(&AT, 4, 2, AT_data);
    arm_mat_trans_f32(&A, &AT);

    // (A^T * A) (4x4)
    float32_t AT_A_data[4 * 4];
    arm_matrix_instance_f32 AT_A;
    arm_mat_init_f32(&AT_A, 4, 4, AT_A_data);
    arm_mat_mult_f32(&AT, &A, &AT_A);

    // (A^T * A)^-1 (4x4)
    float32_t AT_A_inv_data[4 * 4];
    arm_matrix_instance_f32 AT_A_inv;
    arm_mat_init_f32(&AT_A_inv, 4, 4, AT_A_inv_data);
    arm_mat_inverse_f32(&AT_A, &AT_A_inv);

    // (A^T * B) (4x1)
    float32_t AT_B_data[4 * 1];
    arm_matrix_instance_f32 AT_B;
    arm_mat_init_f32(&AT_B, 4, 1, AT_B_data);
    arm_mat_mult_f32(&AT, &B, &AT_B);

    // X = (A^T * A)^-1 * A^T * B (4x1)
    float32_t X_data[4 * 1]; // X = [x, y, z, R0]^T
    arm_matrix_instance_f32 X;
    arm_mat_init_f32(&X, 4, 1, X_data);
    arm_mat_mult_f32(&AT_A_inv, &AT_B, &X);

    // Extract the estimated position coordinates
    *x_out = X_data[0];
    *y_out = X_data[1];
    *z_out = X_data[2];

    // Note: X_data[3] contains the estimated R0 (distance from source to H0)
}
