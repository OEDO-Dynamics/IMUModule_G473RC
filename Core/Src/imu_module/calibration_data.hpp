#pragma once

#include "Eigen/Dense"
#include <array>
#include <cmath>
#include <tuple>
using Vector3f = Eigen::Vector3f;

constexpr size_t NUM_SENSOR = 32;

static constexpr float raw_gyro_var = 0.0023;
static constexpr float raw_acc_var = 0.009;

// 生値のジャイロのバイアス[rad/s]
const static std::array<Vector3f, NUM_SENSOR> gyro_biases = {
	Vector3f{5.409008e-03, -1.265061e-02, -7.487579e-03},
	Vector3f{4.346713e-03, -8.332406e-03, -6.815627e-03},
	Vector3f{4.344677e-03, -5.226767e-03, -1.032362e-04},
	Vector3f{-1.647504e-03, -3.103195e-03, -6.930673e-03},
	Vector3f{2.845207e-03, -4.735835e-03, -5.990755e-03},
	Vector3f{3.285233e-03, -4.185038e-03, -6.528928e-03},
	Vector3f{-1.164106e-03, -5.012760e-03, -1.981443e-03},
	Vector3f{3.568878e-03, -1.213545e-02, -1.064372e-02},
	Vector3f{2.669074e-03, -3.582928e-03, -3.870442e-03},
	Vector3f{6.612209e-03, -1.047858e-02, -1.375098e-02},
	Vector3f{9.697893e-03, -7.120449e-03, -6.118223e-03},
	Vector3f{-5.487199e-03, -1.191635e-02, -7.452556e-04},
	Vector3f{4.392121e-04, -8.181115e-03, -3.009122e-03},
	Vector3f{3.563381e-03, -9.320378e-03, -3.167133e-03},
	Vector3f{8.808677e-04, -2.601471e-03, -3.271387e-03},
	Vector3f{2.403347e-03, -1.081028e-02, -6.931081e-03},
	Vector3f{2.701653e-03, -9.249925e-03, -6.982190e-03},
	Vector3f{8.289034e-03, -7.196400e-03, -4.748052e-03},
	Vector3f{6.169332e-03, -1.393424e-02, -5.271360e-03},
	Vector3f{6.920492e-03, -6.366234e-03, -2.118073e-03},
	Vector3f{9.483276e-03, -6.920492e-03, -1.187889e-02},
	Vector3f{9.140580e-03, -1.364245e-02, -1.093958e-02},
	Vector3f{2.046195e-03, -1.135436e-02, -6.262998e-03},
	Vector3f{8.406320e-03, -7.722558e-03, -1.394442e-02},
	Vector3f{5.144503e-03, -9.485312e-03, -4.435493e-03},
	Vector3f{3.625485e-03, -1.542028e-03, -5.233690e-03},
	Vector3f{1.656056e-03, -1.103874e-02, -7.086851e-03},
	Vector3f{3.352225e-03, -7.956520e-03, 1.828523e-04},
	Vector3f{6.202929e-03, -1.465364e-02, -2.576630e-03},
	Vector3f{5.823378e-03, -8.623585e-03, -1.932370e-03},
	Vector3f{-9.380854e-04, -3.568268e-03, -5.164255e-03},
	Vector3f{7.736405e-03, -3.029077e-03, -1.261233e-02},
};

// 生値の加速度センサのバイアス[m/s^2]
const static std::array<Vector3f, NUM_SENSOR> acc_biases = {
	Vector3f{1.406812e-01, -1.861261e-01, 1.267070e-01},
	Vector3f{6.828239e-02, -1.639460e-01, 2.313709e-01},
	Vector3f{7.953445e-02, -2.179335e-01, 1.899917e-01},
	Vector3f{7.304830e-02, -2.344932e-01, 7.871753e-02},
	Vector3f{1.277296e-01, -1.555868e-01, 1.329955e-01},
	Vector3f{6.432091e-02, -1.691200e-01, 1.190236e-01},
	Vector3f{5.913446e-02, -2.137163e-01, 1.997049e-01},
	Vector3f{1.793748e-01, -1.993547e-01, 6.646788e-02},
	Vector3f{3.962374e-02, -2.951131e-01, 2.331703e-01},
	Vector3f{1.328989e-01, -1.545621e-01, 2.378947e-02},
	Vector3f{9.226383e-02, -2.493223e-01, 1.080398e-01},
	Vector3f{7.671575e-02, -1.439948e-01, -1.934811e-02},
	Vector3f{9.254174e-02, -2.619267e-01, 1.680376e-01},
	Vector3f{5.669079e-02, -1.466463e-01, 9.644044e-02},
	Vector3f{4.150749e-02, -1.965354e-01, 1.493331e-01},
	Vector3f{1.540654e-01, -1.561497e-01, 2.336569e-01},
	Vector3f{1.557368e-01, -1.578592e-01, 1.026001e-01},
	Vector3f{2.640485e-02, -1.645861e-01, 7.731669e-02},
	Vector3f{3.099128e-02, -1.065413e-01, 1.149052e-01},
	Vector3f{-1.873148e-04, -2.713033e-01, 8.726326e-02},
	Vector3f{9.884893e-02, -1.686172e-01, 2.253059e-01},
	Vector3f{1.137643e-01, -1.534551e-01, 4.152200e-02},
	Vector3f{6.187083e-02, -1.227710e-01, 1.666366e-01},
	Vector3f{1.663749e-01, -7.949436e-02, -4.169310e-02},
	Vector3f{1.711440e-01, -1.221654e-01, 1.921045e-01},
	Vector3f{1.130657e-02, -2.309656e-01, 2.462700e-01},
	Vector3f{7.071813e-02, -1.651851e-01, 1.960797e-01},
	Vector3f{3.430703e-02, -1.986218e-01, 1.344417e-01},
	Vector3f{8.931945e-02, -1.722364e-01, 1.903358e-01},
	Vector3f{3.590222e-02, -2.440201e-01, 7.160447e-02},
	Vector3f{1.401518e-01, -6.497096e-02, 1.060116e-01},
	Vector3f{8.526931e-03, -2.601444e-01, 2.273941e-01},
};

// struct EulerAngleXYZ {
//     float alpha;
//     float beta;
//     float gamma;
// };

// using Matrix3f = Eigen::Matrix3f;

// // IMUの取り付け姿勢
// constexpr static std::array<EulerAngleXYZ, NUM_SENSOR> imu_pose_init = {
//     // Tops
//     EulerAngleXYZ{0.0, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{0.0, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{0.0, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{0.0, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{0.0, 0.0, -3 * M_PI / 2}, //

//     // Bottoms
//     EulerAngleXYZ{-M_PI, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{-M_PI, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{-M_PI, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -3 * M_PI / 2}, //

//     EulerAngleXYZ{-M_PI, 0.0, -0 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -1 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -2 * M_PI / 2}, //
//     EulerAngleXYZ{-M_PI, 0.0, -3 * M_PI / 2}, //
// };

// static Matrix3f gen_rotate_matrix(const EulerAngleXYZ &angle) {
//     Matrix3f rot;

//     float cos_alpha = std::cos(angle.alpha);
//     float sin_alpha = std::sin(angle.alpha);
//     float cos_beta = std::cos(angle.beta);
//     float sin_beta = std::sin(angle.beta);
//     float cos_gamma = std::cos(angle.gamma);
//     float sin_gamma = std::sin(angle.gamma);

//     rot(0, 0) = cos_gamma * cos_beta;
//     rot(0, 1) = cos_gamma * sin_beta * sin_alpha - sin_gamma * cos_alpha;
//     rot(0, 2) = cos_gamma * sin_beta * cos_alpha + sin_gamma * sin_alpha;
//     rot(1, 0) = sin_gamma * cos_beta;
//     rot(1, 1) = sin_gamma * sin_beta * sin_alpha + cos_gamma * cos_alpha;
//     rot(1, 2) = sin_gamma * sin_beta * cos_alpha - cos_gamma * sin_alpha;
//     rot(2, 0) = -sin_beta;
//     rot(2, 1) = cos_beta * sin_alpha;
//     rot(2, 2) = cos_beta * cos_alpha;

//     return rot;
// }

// static const std::array<Matrix3f, NUM_SENSOR> imu_pose_rot = {
//     gen_rotate_matrix(imu_pose_init[0]),  //
//     gen_rotate_matrix(imu_pose_init[1]),  //
//     gen_rotate_matrix(imu_pose_init[2]),  //
//     gen_rotate_matrix(imu_pose_init[3]),  //
//     gen_rotate_matrix(imu_pose_init[4]),  //
//     gen_rotate_matrix(imu_pose_init[5]),  //
//     gen_rotate_matrix(imu_pose_init[6]),  //
//     gen_rotate_matrix(imu_pose_init[7]),  //
//     gen_rotate_matrix(imu_pose_init[8]),  //
//     gen_rotate_matrix(imu_pose_init[9]),  //
//     gen_rotate_matrix(imu_pose_init[10]), //
//     gen_rotate_matrix(imu_pose_init[11]), //
//     gen_rotate_matrix(imu_pose_init[12]), //
//     gen_rotate_matrix(imu_pose_init[13]), //
//     gen_rotate_matrix(imu_pose_init[14]), //
//     gen_rotate_matrix(imu_pose_init[15]), //

//     gen_rotate_matrix(imu_pose_init[16]), //
//     gen_rotate_matrix(imu_pose_init[17]), //
//     gen_rotate_matrix(imu_pose_init[18]), //
//     gen_rotate_matrix(imu_pose_init[19]), //
//     gen_rotate_matrix(imu_pose_init[20]), //
//     gen_rotate_matrix(imu_pose_init[21]), //
//     gen_rotate_matrix(imu_pose_init[22]), //
//     gen_rotate_matrix(imu_pose_init[23]), //
//     gen_rotate_matrix(imu_pose_init[24]), //
//     gen_rotate_matrix(imu_pose_init[25]), //
//     gen_rotate_matrix(imu_pose_init[26]), //
//     gen_rotate_matrix(imu_pose_init[27]), //
//     gen_rotate_matrix(imu_pose_init[28]), //
//     gen_rotate_matrix(imu_pose_init[29]), //
//     gen_rotate_matrix(imu_pose_init[30]), //
//     gen_rotate_matrix(imu_pose_init[31]), //
// };
