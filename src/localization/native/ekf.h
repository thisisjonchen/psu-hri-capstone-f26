#pragma once
#include <cstddef>
#include <cstdint>

extern "C" {
int pals_ekf_imu_means(const double*, const double*, double, double*, double*);
int pals_ekf_predict(double*, double*, const double*, const double*, const double*, const double*, double);
// Integrated interval layout: start, end, quaternion xyzw, delta velocity in start-body axes.
int pals_ekf_predict_integrated(double*, double*, const double*, const double*, const double*, double, double);
int pals_ekf_project_integrated(double*, double*, const double*, std::size_t,
                              const double*, const double*, double);
// Continuous vertical output: [height, climb rate], current EKF reference, IMU delta velocity.
int pals_ekf_vertical_output(double*, double, double, double, double);
// xy_only applies the gain to horizontal position alone.
int pals_ekf_correct(double*, double*, const double*, const double*, const double*, std::size_t,
                     double, int, double*, double*);
std::ptrdiff_t pals_camera_indices(const double*, const double*, const double*, const double*,
                                   const double*, std::size_t, double, double, double, std::int64_t*);
std::ptrdiff_t pals_camera_linearize(const double*, const double*, const double*, const double*,
    const double*, const double*, const double*, const double*, std::size_t, double, double, double,
    std::int64_t*, double*, double*);
}

namespace pals {
enum class CorrectionKind { full, horizontal_position, floor_tilt };
int correct_state(double*, double*, const double*, const double*, const double*, std::size_t,
                  double, CorrectionKind, double*, double*);
// The optional accumulator receives the signed world-Z accelerometer bias correction.
int predict_integrated(double*, double*, const double*, const double*, const double*,
                       double, double, double*);
int project_integrated(double*, double*, const double*, std::size_t,
                       const double*, const double*, double, double*);
int track_vertical_output(double*, double, double, double, double, double time_constant);
}
