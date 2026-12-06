#pragma once
#include "ekf.h"
#include <opencv2/core.hpp>
#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace pals {
using Vec = cv::Vec3d;
using Rotation = cv::Matx33d;
using Quaternion = cv::Vec4d;
constexpr double vertical_accel_noise_stddev = .30;
constexpr double velocity_output_time_constant = .05;
Rotation rotation(const Quaternion& q);
Rotation skew(const Vec& v);
Quaternion product(const Quaternion& a, const Quaternion& b);

struct Profile {
    double acceleration_scale, gyro_scale, delay;
    double camera_delay = 0.;
    double initial_rest_seconds = 8.;
    int initial_uwb_fixes = 40;
    double camera_min_height = .1, camera_max_floor_distance = 1.5, camera_pixel_stddev = 1.5;
    Vec acceleration_offset, range_offset, range_beam, camera_offset, uwb_offset;
    Rotation imu_rotation, camera_rotation;
    void validate() const;
};

struct Imu {
    double stamp, duration;
    Quaternion delta_rotation;
    Vec delta_velocity;
    void means(Vec& force, Vec& rate) const;
    std::array<double,9> packet() const;
};
struct RangeSample { double stamp, distance, minimum, maximum; };
struct UwbRange { Vec anchor; double distance; };
bool valid_range(double distance, double minimum, double maximum);
Imu calibrated_imu(double duration, const Quaternion&, const Vec&, const Profile&);

struct ProjectionTrace {
    static constexpr std::size_t max_ranges = 64;
    struct RangeCorrection { double stamp, velocity_delta; bool accepted; };
    std::array<RangeCorrection, max_ranges> ranges;
    std::size_t range_count = 0;
    double imu_velocity_delta = 0., accel_bias_velocity_delta = 0.;
};

struct Filter {
    std::array<double, 16> state = {};
    std::array<double, 225> covariance = {};
    double stamp = 0.;
    Vec position() const { return Vec(state.data()); }
    Vec velocity() const { return Vec(state.data()+3); }
    Quaternion quaternion() const { return Quaternion(state.data()+6); }
    Vec acceleration_bias() const { return Vec(state.data()+10); }
    Vec gyro_bias() const { return Vec(state.data()+13); }
    void initialize(double x, double y, double xy_variance, double height, const Quaternion&,
                    const Vec& acceleration_bias, const Vec& gyro_bias);
    bool predict(const Imu&, double end, double* bias_up_delta = nullptr);
    bool project(const std::vector<Imu>&);
    bool project(const std::vector<Imu>&, const std::vector<RangeSample>&, const Profile&,
                 ProjectionTrace* trace = nullptr, double vertical_accel_noise_scale = 1.);
    bool correct_range(double distance, const Profile&, double* innovation = nullptr);
    bool correct(const cv::Mat& innovation, const cv::Mat& observation, const cv::Mat& noise, double gate,
                 bool xy_only = false);
    bool correct_floor_tilt(const Vec& force);
    void reset_height(double height, const Vec& attitude_jacobian, double variance);
    cv::Mat public_covariance() const;
    bool navigation_variance_valid() const;
private:
    bool correct(const cv::Mat&, const cv::Mat&, const cv::Mat&, double, CorrectionKind);
    using ImuIterator = std::vector<Imu>::const_iterator;
    bool predict(const Imu&, double end, double* bias_up_delta, const double* process_noise);
    bool project(ImuIterator begin, ImuIterator end, double* bias_up_delta,
                 const double* process_noise);
};

struct Output {
    Quaternion quaternion;
    Vec velocity, rate;
    std::array<double, 36> pose_covariance, twist_covariance;
};
Output body_output(const Filter&, const Vec& angular_rate);
bool track_motion_output(const Filter& estimate, const Filter* previous,
                         const std::vector<Imu>& intervals, std::array<double,2>& vertical,
                         double* imu_velocity_delta = nullptr, std::array<double,2>* fast_vertical = nullptr,
                         cv::Vec2d* horizontal = nullptr);

struct RangeTrace {
    std::uint64_t sequence = 0;
    double stamp = 0., innovation = std::numeric_limits<double>::quiet_NaN();
    double height_before = 0., height_after = 0., velocity_before = 0., velocity_after = 0.;
    double bias_up_before = 0., bias_up_after = 0.;
    bool accepted = false, ground_reset = false;
};

struct Snapshot {
    Filter filter;
    RangeTrace range_trace;
    std::int64_t origin_ns = 0;
    bool initialized = false, reference_valid = true, waiting_for_uwb = false;
    bool uwb_reference_valid = true;
    // Aid stamps are relative to origin_ns, in seconds.
    double delay = 0.;
    double range_aid = -1.e100, horizontal_aid = -1.e100;
    double uwb_aid = -1.e100;
    std::uint64_t uwb_late = 0, uwb_rejected = 0;
    std::uint64_t floor_tilt_updates = 0;
    double takeoff_deadline = -1.e100;
    std::string fault;
    bool range_ready(double now) const;
    bool ready(double now, const Filter& estimate, std::string& reason) const;
};

struct Camera {
    int width, height;
    cv::Mat matrix, distortion;
    std::string model;
    std::vector<cv::Point2d> centers;
    std::vector<Vec> rays;
    cv::Mat previous;
    double previous_stamp = std::numeric_limits<double>::quiet_NaN();
    Camera(int width, int height, const std::vector<double>& matrix,
           const std::vector<double>& distortion, const std::string& model);
    std::vector<Vec> undistort(const std::vector<cv::Point2d>& pixels) const;
};

class LiveEKF {
public:
    explicit LiveEKF(const Profile&);
    void mode(const std::string&, double received);
    void camera(int width, int height, const std::vector<double>& matrix,
                const std::vector<double>& distortion, const std::string& model);
    void range(std::int64_t stamp, double distance, double minimum, double maximum);
    void image(std::int64_t stamp, const std::vector<unsigned char>& encoded);
    // Multilaterated positions establish the initial room reference.
    void uwb(std::int64_t stamp, double x, double y, double variance);
    void uwb_ranges(std::int64_t stamp, const std::vector<UwbRange>&);
    void invalidate_uwb_reference();
    void imu(std::int64_t stamp, Imu sample, double received, const Vec& force, const Vec& rate);
    Snapshot snapshot() const;
private:
    struct Measurement {
        double stamp, end = 0., value = 0.;
        bool ground_rest = false;
        std::string sensor;
        Vec rate, force;
        cv::Mat previous, image;
        std::shared_ptr<Camera> camera;
        std::vector<UwbRange> uwb_ranges;
    };
    struct Range { std::int64_t stamp = 0; double value = 0.; } range_;
    struct Initial { Vec force, rate; double range; std::int64_t stamp; };
    struct Fix { std::int64_t stamp; double x, y, variance; };
    struct AngularInterval { double start, end; Vec rate; };
    Profile profile_;
    Filter filter_;
    RangeTrace range_trace_;
    std::shared_ptr<Camera> camera_;
    std::deque<Imu> imu_;
    std::deque<AngularInterval> angular_;
    std::deque<std::pair<std::int64_t, Vec>> startup_rates_;
    std::map<std::pair<double, std::string>, Measurement> measurements_;
    std::deque<Initial> initial_;
    std::deque<Fix> uwb_initial_;
    std::int64_t origin_ns_ = 0, last_imu_ns_ = 0, rest_since_ = 0;
    double last_imu_ = 0., closed_through_ = -1.e-9, mode_at_ = -1.e100;
    double ground_range_ = -1., rest_range_ = 0., stationary_duration_ = 0.;
    Vec rest_force_, stationary_angle_ = Vec(0., 0., 0.);
    double floor_tilt_after_ = 0., floor_force_duration_ = 0.;
    Vec floor_force_ = Vec(0.,0.,0.);
    bool was_stationary_ = false, reference_valid_ = true;
    bool uwb_reference_valid_ = true;
    std::uint64_t uwb_late_ = 0, uwb_rejected_ = 0;
    std::uint64_t floor_tilt_updates_ = 0;
    bool takeoff_handoff_ = false;
    std::map<std::string, double> last_aid_;
    std::string mode_, fault_;
    void clear_rest();
    bool ground_rest_allowed() const;
    bool ground_rest(std::int64_t stamp, double received, const Vec&, const Vec&);
    void queue(const Measurement&);
    void drain(double through);
    bool correct(const Measurement&);
    bool correct_uwb(const Measurement&);
    bool correct_camera(const Measurement&, const Vec& rate);
    bool mean_rate(double start, double end, Vec& rate) const;
    void check_reference(double stamp);
};
}
