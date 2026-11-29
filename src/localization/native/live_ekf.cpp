#include "live_ekf.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pals {
namespace {
constexpr double gravity_m_s2 = 9.8;
constexpr double uwb_range_check_variance = .10*.10;
// Repeated slant ranges can share a persistent bias. Give them less authority
// than the short-term innovation check suggests.
constexpr double uwb_range_fusion_variance = .45*.45;
const Vec gravity(0., 0., -gravity_m_s2);
std::array<double, 225> density() {
    std::array<double, 225> result = {};
    const double noise[] = {0., .3*.3, .015*.015, .02*.02, .001*.001};
    for (int i=0; i<15; ++i) result[16*i]=noise[i/3];
    result[16*5]=vertical_accel_noise_stddev*vertical_accel_noise_stddev;
    return result;
}
const auto noise = density();
bool finite(const Vec& v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
void require(bool valid, const char* reason) { if (!valid) throw std::invalid_argument(reason); }
bool proper(const Rotation& r) {
    return cv::checkRange(cv::Mat(r)) && cv::norm(cv::Mat(r.t()*r-Rotation::eye()), cv::NORM_INF)<=1.e-8
        && std::abs(cv::determinant(r)-1.)<=1.e-8;
}
cv::Mat covariance_view(const Filter& f) {
    return cv::Mat(15,15,CV_64F,const_cast<double*>(f.covariance.data()));
}
void block(cv::Mat& m, int row, int column, const Rotation& value) {
    cv::Mat(value).copyTo(m(cv::Rect(column,row,3,3)));
}
cv::Mat column(const Vec& v) { return cv::Mat(v).clone(); }
double corner_strength(const cv::Mat& image, int x, int y) {
    int sum_xx=0, sum_xy=0, sum_yy=0;
    for (int dy=-3;dy<=3;++dy) {
        const auto* row=image.ptr<unsigned char>(y+dy);
        const auto* above=image.ptr<unsigned char>(y+dy-1);
        const auto* below=image.ptr<unsigned char>(y+dy+1);
        for (int dx=-3;dx<=3;++dx) {
            const int column=x+dx;
            const int gx=int(row[column+1])-int(row[column-1]);
            const int gy=int(below[column])-int(above[column]);
            sum_xx+=gx*gx;
            sum_xy+=gx*gy;
            sum_yy+=gy*gy;
        }
    }
    // Twice the smaller eigenvalue measures how well the patch constrains motion in both directions.
    return sum_xx+sum_yy-std::hypot(double(sum_xx-sum_yy),double(2*sum_xy));
}
std::vector<int> spread(int size, int limit) {
    std::vector<int> result;
    const int count=std::min(size,limit);
    for (int i=0; i<count; ++i) result.push_back(size<=limit ? i : int(double(i)*(size-1)/(limit-1)));
    return result;
}
double median(std::vector<double> values) {
    std::sort(values.begin(),values.end());
    const std::size_t n=values.size();
    return (values[n/2]+values[(n-1)/2])/2.;
}
}

Rotation skew(const Vec& v) { return Rotation(0.,-v[2],v[1],v[2],0.,-v[0],-v[1],v[0],0.); }
Rotation rotation(const Quaternion& q) {
    const double n=cv::norm(q);
    require(std::isfinite(n) && n>=1.e-6,"Invalid quaternion");
    const double x=q[0]/n,y=q[1]/n,z=q[2]/n,w=q[3]/n;
    return Rotation(1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                    2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                    2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y));
}
Quaternion product(const Quaternion& a, const Quaternion& b) {
    return Quaternion(a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],
        a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],
        a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],
        a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]);
}
void Profile::validate() const {
    require(proper(imu_rotation) && proper(camera_rotation),"Mounting must be a proper rotation");
    require(std::isfinite(acceleration_scale) && acceleration_scale>0. && std::isfinite(gyro_scale)
            && gyro_scale>0.,"Positive finite IMU scales are required");
    require(finite(acceleration_offset) && finite(range_offset) && finite(camera_offset) && finite(uwb_offset)
            && finite(range_beam) && std::abs(cv::norm(range_beam)-1.)<=1.e-8,"Invalid sensor geometry");
    require(std::isfinite(delay) && delay>=0. && delay<=.4,"Live fusion delay must be in [0, 0.4]");
    require(std::isfinite(camera_delay) && camera_delay>=0. && camera_delay<=delay,
            "Camera delay must fit within the fusion delay");
    require(std::isfinite(initial_rest_seconds) && initial_rest_seconds>0. && initial_uwb_fixes>0,
            "Startup requires a positive rest duration and UWB fix count");
    require(std::isfinite(camera_min_height) && std::isfinite(camera_max_floor_distance)
        && camera_min_height>0. && camera_max_floor_distance>0.
        && std::isfinite(camera_pixel_stddev) && camera_pixel_stddev>0.,"Invalid camera measurement settings");
}
void Filter::initialize(double x, double y, double xy_variance, double height, const Quaternion& q,
                        const Vec& ba, const Vec& bg) {
    state.fill(0.); state[0]=x; state[1]=y; state[2]=height;
    std::copy(q.val,q.val+4,state.begin()+6);
    std::copy(ba.val,ba.val+3,state.begin()+10);
    std::copy(bg.val,bg.val+3,state.begin()+13);
    const double pi=std::acos(-1.);
    const double xy=std::sqrt(xy_variance);
    const double sd[]={xy,xy,.1,.2,.2,.2,pi/18,pi/18,pi/36,.5,.5,.5,.05,.05,.05};
    cv::Mat initial=cv::Mat::zeros(15,15,CV_64F), transform=cv::Mat::eye(15,15,CV_64F);
    for (int i=0; i<15; ++i) initial.at<double>(i,i)=sd[i]*sd[i];
    const Rotation r=rotation(q);
    block(transform,0,6,skew(position())*r); block(transform,3,6,skew(velocity())*r); block(transform,6,6,r);
    cv::Mat converted=transform*initial*transform.t();
    std::copy(converted.ptr<double>(),converted.ptr<double>()+225,covariance.begin());
    stamp=0.;
}
void Imu::means(Vec& force, Vec& rate) const {
    require(!pals_ekf_imu_means(delta_rotation.val,delta_velocity.val,duration,force.val,rate.val),
            "Invalid integrated IMU interval");
}
std::array<double,9> Imu::packet() const {
    return {{stamp-duration,stamp,delta_rotation[0],delta_rotation[1],delta_rotation[2],delta_rotation[3],
             delta_velocity[0],delta_velocity[1],delta_velocity[2]}};
}
Imu calibrated_imu(double duration,const Quaternion& q,const Vec& dv,const Profile& profile) {
    Imu sample{0.,duration,q,dv}; Vec force,rate;
    sample.means(force,rate);
    const Vec vector=profile.imu_rotation*Vec(q[0],q[1],q[2]);
    sample.delta_rotation=Quaternion(vector[0],vector[1],vector[2],q[3])/cv::norm(q);
    Quaternion half=sample.delta_rotation; half[3]+=1.; half/=cv::norm(half);
    const Vec offset=profile.imu_rotation*(profile.acceleration_offset*profile.acceleration_scale);
    sample.delta_velocity=profile.imu_rotation*dv-rotation(half)*offset*duration;
    return sample;
}

bool Filter::predict(const Imu& sample, double end, double* bias_up_delta) {
    return predict(sample,end,bias_up_delta,noise.data());
}
bool Filter::predict(const Imu& sample,double end,double* bias_up_delta,const double* process_noise) {
    if (!(end>stamp && end-stamp<=.2)) return false;
    auto s=state; auto p=covariance;
    const auto packet=sample.packet();
    if (predict_integrated(s.data(),p.data(),packet.data(),gravity.val,process_noise,stamp,end,bias_up_delta)) return false;
    state=s; covariance=p; stamp=end;
    return true;
}
bool Filter::project(const std::vector<Imu>& samples) {
    return project(samples.begin(),samples.end(),nullptr,noise.data());
}
bool Filter::project(ImuIterator begin,ImuIterator end,double* bias_up_delta,const double* process_noise) {
    if (begin==end) return true;
    std::vector<double> intervals; intervals.reserve((end-begin)*9);
    for (auto it=begin;it!=end;++it) {
        const Imu& s=*it;
        if (s.stamp<=stamp) continue;
        const auto packet=s.packet();
        intervals.insert(intervals.end(),packet.begin(),packet.end());
    }
    if (intervals.empty()) return true;
    auto s=state; auto p=covariance;
    if (project_integrated(s.data(),p.data(),intervals.data(),intervals.size()/9,
        gravity.val,process_noise,stamp,bias_up_delta)) return false;
    state=s; covariance=p; stamp=intervals[intervals.size()-8];
    return true;
}
bool valid_range(double distance,double minimum,double maximum) {
    return std::isfinite(distance) && std::isfinite(minimum) && std::isfinite(maximum)
        && 0.<=minimum && minimum<maximum && distance>=minimum && distance<=maximum;
}
bool Filter::correct_range(double distance,const Profile& profile,double* innovation) {
    const Rotation r=rotation(quaternion());
    const Vec center=position()+r*profile.range_offset,direction=r*profile.range_beam;
    if (!std::isfinite(distance) || direction[2]>=-.1) return false;
    const double predicted=-center[2]/direction[2];
    if (innovation) *innovation=distance-predicted;
    cv::Mat h=cv::Mat::zeros(1,15,CV_64F);
    h.at<double>(0,2)=-1./direction[2];
    const Rotation a=r*skew(profile.range_offset),b=r*skew(profile.range_beam);
    for (int j=0;j<3;++j) h.at<double>(0,6+j)=(a(2,j)+predicted*b(2,j))/direction[2];
    return correct((cv::Mat_<double>(1,1)<<distance-predicted),h,cv::Mat::eye(1,1,CV_64F)*(.02*.02),6.63);
}
bool Filter::project(const std::vector<Imu>& samples,const std::vector<RangeSample>& ranges,
                     const Profile& profile,ProjectionTrace* trace,double vertical_accel_noise_scale) {
    double range_velocity_delta=0.;
    double* bias_up_delta=nullptr;
    if (trace) {
        trace->range_count=0;
        trace->imu_velocity_delta=trace->accel_bias_velocity_delta=0.;
        bias_up_delta=&trace->accel_bias_velocity_delta;
    }
    if (samples.empty()) return true;
    const double* process_noise=noise.data();
    std::array<double,225> scaled_noise;
    if (vertical_accel_noise_scale!=1.) {
        if (!std::isfinite(vertical_accel_noise_scale) || vertical_accel_noise_scale<=0.) return false;
        scaled_noise=noise;
        // The velocity process noise block is in world axes. Index 5 is vertical velocity.
        scaled_noise[16*5]*=vertical_accel_noise_scale*vertical_accel_noise_scale;
        process_noise=scaled_noise.data();
    }
    Filter projected=*this;
    auto next=samples.begin();
    double last_range=stamp;
    for (const auto& range:ranges) {
        if (!std::isfinite(range.stamp) || range.stamp<=last_range || range.stamp>samples.back().stamp
            || !valid_range(range.distance,range.minimum,range.maximum)) continue;
        last_range=range.stamp;
        const auto begin=next;
        while (next!=samples.end() && next->stamp<=range.stamp) ++next;
        if (!projected.project(begin,next,bias_up_delta,process_noise)) return false;
        if (range.stamp>projected.stamp && (next==samples.end()
            || !projected.predict(*next,range.stamp,bias_up_delta,process_noise))) return false;
        // A gated range is skipped; only invalid IMU prediction fails projection.
        const double velocity_before=projected.state[5];
        const bool accepted=projected.correct_range(range.distance,profile);
        if (trace) {
            const double change=projected.state[5]-velocity_before;
            range_velocity_delta+=change;
            if (trace->range_count<trace->ranges.size())
                trace->ranges[trace->range_count++]={range.stamp,change,accepted};
        }
    }
    if (!projected.project(next,samples.end(),bias_up_delta,process_noise)) return false;
    if (trace) {
        trace->imu_velocity_delta=projected.state[5]-state[5]-range_velocity_delta
            -trace->accel_bias_velocity_delta;
    }
    *this=projected;
    return true;
}
bool track_motion_output(const Filter& estimate, const Filter* previous,
                         const std::vector<Imu>& intervals, std::array<double,2>& vertical,
                         double* imu_velocity_delta, std::array<double,2>* fast_vertical,
                         cv::Vec2d* horizontal) {
    if (!std::isfinite(estimate.stamp) || !std::isfinite(estimate.state[2])
        || !std::isfinite(estimate.state[5])) return false;
    // Output may pause while range is unavailable even though fusion keeps running.
    // After a gap, resume from the fresh EKF instead of projecting an expired output.
    if (!previous || estimate.stamp-previous->stamp>.5) {
        vertical={{estimate.state[2],estimate.state[5]}};
        if (fast_vertical) *fast_vertical=vertical;
        if (horizontal) *horizontal=cv::Vec2d(estimate.state.data()+3);
        if (imu_velocity_delta) *imu_velocity_delta=0.;
        return true;
    }
    Filter predicted=*previous;
    if (!predicted.project(intervals)) return false;
    const Vec delta=predicted.velocity()-previous->velocity();
    if (imu_velocity_delta) *imu_velocity_delta=delta[2];
    const double dt=estimate.stamp-previous->stamp;
    if (pals_ekf_vertical_output(vertical.data(),estimate.state[2],estimate.state[5],delta[2],dt)) return false;
    if (fast_vertical && track_vertical_output(fast_vertical->data(),estimate.state[2],estimate.state[5],
                                                delta[2],dt,velocity_output_time_constant)) *fast_vertical=vertical;
    if (horizontal) {
        const cv::Vec2d reference(estimate.state.data()+3);
        const cv::Vec2d prediction=*horizontal+cv::Vec2d(delta[0],delta[1]);
        const double decay=std::exp(-dt/velocity_output_time_constant);
        *horizontal=reference+decay*(prediction-reference);
    }
    return true;
}
bool Filter::correct(const cv::Mat& innovation, const cv::Mat& h, const cv::Mat& r, double gate, bool xy_only) {
    return correct(innovation,h,r,gate,xy_only ? CorrectionKind::horizontal_position : CorrectionKind::full);
}
bool Filter::correct(const cv::Mat& innovation, const cv::Mat& h, const cv::Mat& r, double gate,
                     CorrectionKind kind) {
    if (!cv::checkRange(innovation) || !cv::checkRange(h) || !cv::checkRange(r)) return false;
    auto s=state; auto p=covariance;
    cv::Mat total(r.rows,r.cols,CV_64F); double nis=0.;
    if (correct_state(s.data(),p.data(),innovation.ptr<double>(),h.ptr<double>(),r.ptr<double>(),
                      innovation.rows,gate,kind,total.ptr<double>(),&nis)) return false;
    state=s; covariance=p;
    return true;
}
bool Filter::correct_floor_tilt(const Vec& force) {
    const double magnitude=cv::norm(force);
    if (!std::isfinite(magnitude) || std::abs(magnitude-gravity_m_s2)>.5 || force[2]<=9.) return false;
    const Vec up=rotation(quaternion()).t()*Vec(0.,0.,1.);
    const Vec innovation=force/magnitude-up;
    const auto derivative=skew(up);
    cv::Mat h=cv::Mat::zeros(2,15,CV_64F);
    for (int i=0;i<2;++i) for (int j=0;j<3;++j) h.at<double>(i,6+j)=derivative(i,j);
    // Reference calibrated gravity; cover residual accelerometer bias and floor vibration in the noise.
    return correct((cv::Mat_<double>(2,1)<<innovation[0],innovation[1]),h,
                   cv::Mat::eye(2,2,CV_64F)*(.04*.04),9.21,CorrectionKind::floor_tilt);
}
void Filter::reset_height(double height,const Vec& attitude_jacobian,double variance) {
    // The new height comes from range and attitude, not the rejected height prior.
    cv::Mat reset=cv::Mat::eye(15,15,CV_64F);
    reset.row(2).setTo(0.);
    for (int i=0;i<3;++i) reset.at<double>(2,6+i)=attitude_jacobian[i];
    cv::Mat p=reset*public_covariance()*reset.t();
    p.at<double>(2,2)+=variance;
    const Rotation r=rotation(quaternion());
    cv::Mat transform=cv::Mat::eye(15,15,CV_64F);
    block(transform,0,6,skew(Vec(state[0],state[1],height))*r);
    block(transform,3,6,skew(velocity())*r); block(transform,6,6,r);
    cv::Mat converted=transform*p*transform.t();
    require(std::isfinite(height) && height>0. && std::isfinite(variance) && variance>0.
            && cv::checkRange(converted),"Invalid ground height reset");
    state[2]=height;
    std::copy(converted.ptr<double>(),converted.ptr<double>()+225,covariance.begin());
}
cv::Mat Filter::public_covariance() const {
    cv::Mat t=cv::Mat::eye(15,15,CV_64F);
    block(t,0,6,-skew(position())); block(t,3,6,-skew(velocity()));
    block(t,6,6,rotation(quaternion()).t());
    cv::Mat p=t*covariance_view(*this)*t.t();
    return .5*(p+p.t());
}
bool Filter::navigation_variance_valid() const {
    // Public covariance: internal position error grows with distance from the room origin.
    const cv::Mat p=public_covariance();
    for (int i=0; i<6; ++i) {
        const double variance=p.at<double>(i,i);
        if (!std::isfinite(variance) || variance<0. || variance>.25) return false;
    }
    return true;
}
Output body_output(const Filter& f, const Vec& angular_rate) {
    const Rotation r=rotation(f.quaternion()), flu_to_rfu(0.,-1.,0.,1.,0.,0.,0.,0.,1.);
    const Vec body_velocity=r.t()*f.velocity();
    Output result;
    result.quaternion=product(f.quaternion(),Quaternion(0.,0.,-std::sqrt(.5),std::sqrt(.5)));
    result.velocity=flu_to_rfu*body_velocity;
    result.rate=flu_to_rfu*(angular_rate-f.gyro_bias());
    cv::Mat pose=cv::Mat::zeros(6,15,CV_64F), twist=cv::Mat::zeros(6,15,CV_64F);
    block(pose,0,0,Rotation::eye()); block(pose,3,6,r);
    block(twist,0,3,flu_to_rfu*r.t()); block(twist,0,6,flu_to_rfu*skew(body_velocity));
    block(twist,3,12,-flu_to_rfu);
    const cv::Mat p=f.public_covariance();
    cv::Mat pc=pose*p*pose.t(),tc=twist*p*twist.t();
    for (int i=3;i<6;++i) tc.at<double>(i,i)+=.015*.015/.01;
    require(cv::checkRange(pc) && cv::checkRange(tc) && finite(result.velocity) && finite(result.rate),"Nonfinite output");
    std::copy(pc.ptr<double>(),pc.ptr<double>()+36,result.pose_covariance.begin());
    std::copy(tc.ptr<double>(),tc.ptr<double>()+36,result.twist_covariance.begin());
    return result;
}
bool Snapshot::range_ready(double now) const {
    // Keep the original 0.15 s horizon + 0.5 s range support limit.
    const double age=now-origin_ns/1.e9-range_aid;
    return initialized && age>=0. && age<=std::min(.65,delay+.5);
}
bool Snapshot::ready(double now, const Filter& estimate, std::string& reason) const {
    const double current=now-origin_ns/1.e9;
    if (!fault.empty()) reason=fault;
    else if (!initialized && !uwb_reference_valid) reason="UWB room reference lost; restart localization on the floor";
    else if (waiting_for_uwb) reason="Initializing: waiting for enough valid UWB fixes";
    else if (!initialized) reason="Initializing: disarmed, still on floor, facing +Y with fresh ToF";
    else if (!reference_valid) reason="Reference lost: restart SE on the floor before flight";
    else if (!range_ready(now)) reason="Waiting: fresh ToF height";
    else if (!(current-estimate.stamp>=0. && current-estimate.stamp<=.15)) reason="Waiting: fresh state estimate";
    else if (current-delay-horizontal_aid>.5 && current>takeoff_deadline) reason="Waiting: camera tracking or confirmed rest on floor";
    else if (!estimate.navigation_variance_valid()) reason="Waiting: position or velocity uncertainty too high";
    else { reason="Ready"; return true; }
    return false;
}

Camera::Camera(int w,int h,const std::vector<double>& k,const std::vector<double>& d,const std::string& name)
    :width(w),height(h),model(name) {
    require(w>0 && h>0 && w%16==0 && h%16==0 && k.size()==9,"Invalid camera dimensions or matrix");
    matrix=cv::Mat(3,3,CV_64F,const_cast<double*>(k.data())).clone();
    distortion=cv::Mat(d).clone();
    require(cv::checkRange(matrix) && cv::checkRange(distortion) && k[0]>0. && k[4]>0.
        && std::abs(k[6])<=1.e-8 && std::abs(k[7])<=1.e-8 && std::abs(k[8]-1.)<=1.001e-5,"Invalid lens calibration");
    require((model=="equidistant" && d.size()==4) || model=="plumb_bob" || model=="rational_polynomial","Unsupported lens model");
    for (int y=8;y<h;y+=16) for (int x=8;x<w;x+=16) centers.emplace_back(x,y);
    rays=undistort(centers);
}
std::vector<Vec> Camera::undistort(const std::vector<cv::Point2d>& pixels) const {
    if (pixels.empty()) return {};
    std::vector<cv::Point2d> points;
    if (model=="equidistant") cv::fisheye::undistortPoints(pixels,points,matrix,distortion);
    else cv::undistortPoints(pixels,points,matrix,distortion);
    std::vector<Vec> result; result.reserve(points.size());
    for (const auto& p:points) result.emplace_back(p.x,p.y,1.);
    return result;
}
LiveEKF::LiveEKF(const Profile& p):profile_(p) { p.validate(); }
void LiveEKF::clear_rest() {
    rest_since_=0; initial_.clear(); uwb_initial_.clear();
    floor_force_=Vec(0.,0.,0.); floor_force_duration_=0.;
}
void LiveEKF::mode(const std::string& value,double received) {
    if (value!=mode_) {
        takeoff_handoff_=value=="FLYING" && mode_=="ARMED" && origin_ns_
            && reference_valid_ && rest_since_ && was_stationary_;
        floor_tilt_after_=last_imu_;
        floor_force_=Vec(0.,0.,0.); floor_force_duration_=0.;
    }
    mode_=value; mode_at_=received;
    if (!ground_rest_allowed()) clear_rest();
}
bool LiveEKF::ground_rest_allowed() const {
    // FLYING can continue confirmed ground rest, but cannot start a new rest period.
    return mode_=="DISARMED" || (origin_ns_ && (mode_=="ARMED"
        || (mode_=="FLYING" && rest_since_ && was_stationary_)));
}
void LiveEKF::camera(int width,int height,const std::vector<double>& k,const std::vector<double>& d,const std::string& model) {
    if (camera_ && camera_->width==width && camera_->height==height && camera_->model==model
        && camera_->matrix.total()==k.size() && camera_->distortion.total()==d.size()
        && std::equal(k.begin(),k.end(),camera_->matrix.ptr<double>())
        && std::equal(d.begin(),d.end(),camera_->distortion.ptr<double>())) return;
    camera_=std::make_shared<Camera>(width,height,k,d,model);
    last_aid_.erase("camera");
}
void LiveEKF::range(std::int64_t stamp,double distance,double minimum,double maximum) {
    if (stamp<=0 || !valid_range(distance,minimum,maximum)) {
        range_.stamp=0; clear_rest(); return;
    }
    if (stamp<=range_.stamp) return;
    range_.stamp=stamp; range_.value=distance;
    if (origin_ns_ && fault_.empty()) {
        Measurement m; m.stamp=(stamp-origin_ns_)/1.e9; m.sensor="range";
        m.value=distance;
        m.ground_rest=mode_=="DISARMED" && was_stationary_ && rest_since_
            && (stamp-rest_since_)/1.e9>=.5 && distance>=.015 && distance<=.08
            && std::abs(distance-ground_range_)<.015;
        queue(m);
    }
}
void LiveEKF::image(std::int64_t stamp,const std::vector<unsigned char>& encoded) {
    if (!origin_ns_ || !camera_ || !fault_.empty() || stamp<=0) return;
    stamp-=std::llround(profile_.camera_delay*1.e9);
    const double end=(stamp-origin_ns_)/1.e9;
    if (std::isfinite(camera_->previous_stamp) && end<=camera_->previous_stamp) return;
    cv::Mat decoded;
    try { decoded=cv::imdecode(encoded,cv::IMREAD_GRAYSCALE); } catch (const cv::Exception&) {}
    Measurement m; m.previous=camera_->previous; m.image=decoded;
    const double start=camera_->previous_stamp;
    camera_->previous=decoded; camera_->previous_stamp=end;
    if (decoded.empty() || decoded.rows!=camera_->height || decoded.cols!=camera_->width) {
        camera_->previous.release(); return;
    }
    if (m.previous.empty() || end-start>.2) return;
    m.sensor="camera"; m.stamp=(start+end)/2.; m.end=end; m.value=start; m.camera=camera_;
    queue(m);
}
void LiveEKF::uwb(std::int64_t stamp,double x,double y,double variance) {
    if (origin_ns_ || stamp<=0 || !uwb_reference_valid_ || !fault_.empty()
        || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(variance) || variance<=0.) return;
    if (rest_since_ && stamp>=rest_since_ && (uwb_initial_.empty() || stamp>uwb_initial_.back().stamp))
        uwb_initial_.push_back({stamp,x,y,variance});
}
void LiveEKF::uwb_ranges(std::int64_t stamp,const std::vector<UwbRange>& ranges) {
    if (!origin_ns_ || stamp<=0 || !uwb_reference_valid_ || !fault_.empty()
        || ranges.size()<3 || ranges.size()>4) return;
    Measurement m;
    m.stamp=(stamp-origin_ns_)/1.e9;
    if (m.stamp<=0. || m.stamp<=closed_through_) { ++uwb_late_; return; }
    m.sensor="uwb";
    m.uwb_ranges=ranges;
    queue(m);
}

void LiveEKF::invalidate_uwb_reference() {
    uwb_reference_valid_=false;
    uwb_initial_.clear();
    for (auto it=measurements_.begin();it!=measurements_.end();) {
        if (it->second.sensor=="uwb") it=measurements_.erase(it);
        else ++it;
    }
}

bool LiveEKF::ground_rest(std::int64_t stamp,double received,const Vec& force,const Vec& rate) {
    Vec rest_rate=rate;
    if (origin_ns_) {
        // Average brief gyro noise without relaxing the limit on sustained rotation.
        const double end=(stamp-origin_ns_)/1.e9;
        if (!mean_rate(end-.2,end,rest_rate)) { clear_rest(); return false; }
    } else {
        // The same 0.2 s average at startup, before the filter keeps angular history.
        startup_rates_.push_back({stamp,rate});
        while (stamp-startup_rates_.front().first>200000000LL) startup_rates_.pop_front();
        rest_rate=Vec(0.,0.,0.);
        for (const auto& r:startup_rates_) rest_rate+=r.second;
        rest_rate/=double(startup_rates_.size());
    }
    const double range_age=(stamp-range_.stamp)/1.e9;
    bool quiet=ground_rest_allowed()
        && received-mode_at_>=0. && received-mode_at_<=.5 && range_.stamp>0
        && range_age>=-.1 && range_age<=.3 && range_.value>=.015 && range_.value<=.08
        && cv::norm(rest_rate)<.03 && std::abs(cv::norm(force)-gravity_m_s2)<.5 && force[2]>9.;
    if (quiet && origin_ns_) quiet=cv::norm(rest_rate-filter_.gyro_bias())<.015;
    if (quiet && ground_range_>=0.) quiet=std::abs(range_.value-ground_range_)<.015;
    if (quiet && rest_since_) quiet=cv::norm(force-rest_force_)<.3 && std::abs(range_.value-rest_range_)<.015;
    if (!quiet) { clear_rest(); return false; }
    if (!rest_since_) { rest_since_=stamp; rest_force_=force; rest_range_=range_.value; }
    return (stamp-rest_since_)/1.e9>=.5;
}
void LiveEKF::check_reference(double stamp) {
    const double aiding=std::max(last_aid_.count("camera") ? last_aid_.at("camera") : 0.,
                                 last_aid_.count("zero_velocity") ? last_aid_.at("zero_velocity") : 0.);
    if (stamp-aiding>2.) reference_valid_=false;
}
void LiveEKF::imu(std::int64_t ns,Imu sample,double received,const Vec& force,const Vec& rate) {
    if (!fault_.empty() || ns<=0) return;
    require(finite(force) && finite(rate),"Invalid IMU");
    if (last_imu_ns_) {
        if (ns<=last_imu_ns_) return;
        if ((ns-last_imu_ns_)/1.e9>.2) {
            if (origin_ns_) { fault_="IMU gap; restart the EKF node on the floor"; return; }
            clear_rest();
        }
    }
    last_imu_ns_=ns;
    const double stamp=origin_ns_ ? (ns-origin_ns_)/1.e9 : 0.;
    if (origin_ns_) {
        angular_.push_back({last_imu_,stamp,rate});
        while (!angular_.empty() && angular_.front().end<stamp-profile_.delay-.4) angular_.pop_front();
    }
    const bool stationary=ground_rest(ns,received,force,rate);
    if (!origin_ns_) {
        if (!rest_since_) return;
        initial_.push_back({force,rate,range_.value,ns});
        if ((ns-rest_since_)/1.e9<profile_.initial_rest_seconds) return;
        // Startup can wait indefinitely. Keep both averages in the current rest window.
        while ((ns-initial_.front().stamp)/1.e9>profile_.initial_rest_seconds) initial_.pop_front();
        while (!uwb_initial_.empty() && (ns-uwb_initial_.front().stamp)/1.e9>profile_.initial_rest_seconds)
            uwb_initial_.pop_front();
        if (uwb_initial_.size()<static_cast<std::size_t>(profile_.initial_uwb_fixes)) return;
        double tag_x=0.,tag_y=0.,tag_variance=0.; int fixes=0;
        for (const auto& f:uwb_initial_) if (f.stamp<=ns) {
            tag_x+=f.x; tag_y+=f.y; tag_variance+=f.variance; ++fixes;
        }
        if (fixes<profile_.initial_uwb_fixes) return;
        Vec mean_force(0.,0.,0.),mean_rate(0.,0.,0.); double distance=0.;
        for (const auto& s:initial_) { mean_force+=s.force; mean_rate+=s.rate; distance+=s.range; }
        const double count=initial_.size(); mean_force/=count; mean_rate/=count; distance/=count;
        const Vec up=mean_force/cv::norm(mean_force),cross=up.cross(Vec(0.,0.,1.));
        Quaternion q(cross[0],cross[1],cross[2],1.+up[2]); q/=cv::norm(q);
        // The drone starts facing room +Y.
        const Rotation tilt=rotation(q);
        const double yaw=std::acos(-1.)/2.-std::atan2(tilt(1,0),tilt(0,0));
        q=product(Quaternion(0.,0.,std::sin(yaw/2.),std::cos(yaw/2.)),q);
        const Rotation r=rotation(q);
        const double height=-(r*profile_.range_offset+distance*(r*profile_.range_beam))[2];
        if (!std::isfinite(height) || height<=0.) { fault_="Invalid initial floor geometry"; return; }
        const Vec initial_xy=Vec(tag_x/fixes,tag_y/fixes,0.)-r*profile_.uwb_offset;
        filter_.initialize(initial_xy[0],initial_xy[1],tag_variance/fixes,height,q,
                           mean_force-r.t()*Vec(0.,0.,gravity_m_s2),mean_rate);
        origin_ns_=ns; ground_range_=distance; initial_.clear(); uwb_initial_.clear(); return;
    }
    const double dt=stamp-last_imu_;
    sample.stamp=stamp; imu_.push_back(sample); last_imu_=stamp;
    if (stationary) {
        Measurement m; m.stamp=stamp; m.sensor="zero_velocity"; queue(m);
        if (mode_=="DISARMED" && was_stationary_) {
            floor_force_+=force*dt; floor_force_duration_+=dt;
            if (floor_force_duration_>=.2) {
                m.sensor="floor_tilt"; m.force=floor_force_/floor_force_duration_;
                m.value=floor_force_duration_; queue(m);
                floor_force_=Vec(0.,0.,0.); floor_force_duration_=0.;
            }
        }
        if (was_stationary_) {
            stationary_angle_+=rate*dt; stationary_duration_+=dt;
            if (stationary_duration_>=.2) {
                m.sensor="stationary_gyro"; m.rate=stationary_angle_/stationary_duration_; m.value=stationary_duration_; queue(m);
                stationary_angle_=Vec(0.,0.,0.); stationary_duration_=0.;
            }
        }
    } else { stationary_angle_=Vec(0.,0.,0.); stationary_duration_=0.; }
    was_stationary_=stationary;
    drain(stamp-profile_.delay); check_reference(filter_.stamp);
}
void LiveEKF::queue(const Measurement& m) {
    if (m.stamp<0. || m.stamp<filter_.stamp || m.stamp<=closed_through_
        || m.stamp>last_imu_+std::max(profile_.delay,.1) || measurements_.size()>=512) return;
    measurements_.emplace(std::make_pair(m.stamp,m.sensor),m);
}
void LiveEKF::drain(double through) {
    while (!imu_.empty() && fault_.empty()) {
        const Imu sample=imu_.front();
        const double aid=measurements_.empty() ? std::numeric_limits<double>::infinity() : measurements_.begin()->first.first;
        const double stamp=std::min(sample.stamp,aid);
        if (stamp>through) break;
        if (stamp>filter_.stamp && !filter_.predict(sample,stamp)) { fault_="Invalid IMU prediction"; break; }
        if (sample.stamp==stamp) imu_.pop_front();
        while (!measurements_.empty() && measurements_.begin()->first.first==stamp) {
            Measurement m=measurements_.begin()->second; measurements_.erase(measurements_.begin());
            if (m.sensor=="range") {
                ++range_trace_.sequence;
                range_trace_.stamp=m.stamp;
                range_trace_.innovation=std::numeric_limits<double>::quiet_NaN();
                range_trace_.ground_reset=false;
                range_trace_.height_before=filter_.state[2];
                range_trace_.velocity_before=filter_.state[5];
                range_trace_.bias_up_before=(rotation(filter_.quaternion())*filter_.acceleration_bias())[2];
            }
            const bool accepted=correct(m);
            if (m.sensor=="range") {
                range_trace_.accepted=accepted;
                range_trace_.height_after=filter_.state[2];
                range_trace_.velocity_after=filter_.state[5];
                range_trace_.bias_up_after=(rotation(filter_.quaternion())*filter_.acceleration_bias())[2];
            }
            if (m.sensor=="uwb" && !accepted) ++uwb_rejected_;
            check_reference(stamp);
            if (accepted && (m.sensor=="range" || m.sensor=="camera" || m.sensor=="zero_velocity" || m.sensor=="uwb")) {
                last_aid_[m.sensor]=stamp;
                if (m.sensor=="camera") takeoff_handoff_=false;
            }
        }
    }
    closed_through_=std::max(closed_through_,through);
}
bool LiveEKF::mean_rate(double start,double end,Vec& rate) const {
    if (end<=start || angular_.empty() || start<angular_.front().start || end>angular_.back().end) return false;
    rate=Vec(0.,0.,0.);
    for (const auto& a:angular_) {
        const double overlap=std::min(a.end,end)-std::max(a.start,start);
        if (overlap>0.) rate+=a.rate*overlap;
        if (a.end>=end) break;
    }
    rate/=(end-start); return true;
}
bool LiveEKF::correct(const Measurement& m) {
    if (m.sensor=="floor_tilt") {
        if (mode_!="DISARMED" || !was_stationary_ || !rest_since_
            || m.stamp-m.value<std::max(floor_tilt_after_,(rest_since_-origin_ns_)/1.e9)
            || !filter_.correct_floor_tilt(m.force)) return false;
        ++floor_tilt_updates_;
        return true;
    }
    if (m.sensor=="camera") {
        Vec rate; if (!mean_rate(m.value,m.end,rate)) return false;
        try { return correct_camera(m,rate); } catch (const cv::Exception&) { return false; }
    }
    if (m.sensor=="range") {
        if (filter_.correct_range(m.value,profile_,&range_trace_.innovation)) return true;
        const Rotation r=rotation(filter_.quaternion());
        const Vec direction=r*profile_.range_beam;
        // Range can correct a height prediction that has crossed below the floor.
        if (direction[2]>=-.1) return false;
        const Rotation a=r*skew(profile_.range_offset),b=r*skew(profile_.range_beam);
        // Recover rejected floor range only if rest still holds when delayed fusion reaches it.
        if (!m.ground_rest || mode_!="DISARMED" || !was_stationary_ || !rest_since_
            || m.stamp<(rest_since_-origin_ns_)/1.e9+.5) return false;
        const double height=-(r*profile_.range_offset+m.value*direction)[2];
        if (!std::isfinite(height) || height<=0.) return false;
        const Vec height_jacobian(a(2,0)+m.value*b(2,0),a(2,1)+m.value*b(2,1),a(2,2)+m.value*b(2,2));
        filter_.reset_height(height,height_jacobian,.02*.02*direction[2]*direction[2]);
        range_trace_.ground_reset=true;
        return true;
    }
    if (m.sensor=="uwb") return correct_uwb(m);
    cv::Mat h=cv::Mat::zeros(3,15,CV_64F);
    if (m.sensor=="zero_velocity") {
        block(h,0,3,Rotation::eye()); block(h,0,6,skew(filter_.velocity())*rotation(filter_.quaternion()));
        return filter_.correct(column(-filter_.velocity()),h,cv::Mat::eye(3,3,CV_64F)*(.02*.02),11.34);
    }
    block(h,0,12,Rotation::eye());
    return filter_.correct(column(m.rate-filter_.gyro_bias()),h,cv::Mat::eye(3,3,CV_64F)*(.015*.015/m.value),11.34);
}
bool LiveEKF::correct_uwb(const Measurement& m) {
    const auto height_aid=last_aid_.find("range");
    if (height_aid==last_aid_.end() || m.stamp-height_aid->second>.5) return false;
    const Rotation r=rotation(filter_.quaternion());
    const Vec tag=filter_.position()+r*profile_.uwb_offset;
    const Rotation attitude_derivative=-r*skew(profile_.uwb_offset);
    const cv::Mat covariance=filter_.public_covariance();
    cv::Mat h=cv::Mat::zeros(4,15,CV_64F);
    cv::Mat residual(4,1,CV_64F);
    std::array<double,4> variances;
    cv::Matx22d geometry=cv::Matx22d::zeros();
    int used=0;
    // Gate every link against the same prior before any range can move it.
    for (const auto& measurement:m.uwb_ranges) {
        if (!finite(measurement.anchor) || !std::isfinite(measurement.distance)
            || measurement.distance<=0.) continue;
        const Vec delta=tag-measurement.anchor;
        const double predicted=cv::norm(delta);
        if (!std::isfinite(predicted) || predicted<=1.e-6) continue;
        const Vec direction=delta/predicted, attitude=attitude_derivative.t()*direction;
        const cv::Mat row=h.row(used);
        auto* derivative=h.ptr<double>(used);
        for (int j=0;j<3;++j) {
            derivative[j]=direction[j];
            derivative[6+j]=attitude[j];
        }
        const double error=measurement.distance-predicted;
        const cv::Mat projected=row*covariance;
        const double variance=uwb_range_check_variance+projected.dot(row);
        if (!(variance>0.)) continue;
        const double score=error*error/variance;
        if (!std::isfinite(score) || score>6.25) continue;  // 2.5 sigma per link.
        // Downweight marginal links starting at one sigma.
        variances[used]=uwb_range_fusion_variance*std::max(1.,score);
        residual.at<double>(used)=error;
        const cv::Vec2d xy(direction[0],direction[1]);
        geometry+=xy*xy.t();
        ++used;
    }
    if (used<3 || cv::determinant(geometry)<=1.e-6) return false;
    cv::Mat noise=cv::Mat::zeros(used,used,CV_64F);
    for (int i=0;i<used;++i) noise.at<double>(i,i)=variances[i];
    const double gate=used==3 ? 11.34 : 13.28;  // 99% chi-square, one dimension per link.
    return filter_.correct(residual.rowRange(0,used),h.rowRange(0,used),noise,gate,true);
}
bool LiveEKF::correct_camera(const Measurement& m,const Vec& rate) {
    const double duration=m.end-m.value;
    if (!(duration>0. && duration<=.2)) return false;
    const auto& camera=*m.camera;
    const Rotation r=rotation(filter_.quaternion());
    const double height=(filter_.position()+r*profile_.camera_offset)[2];
    const Vec velocity=filter_.velocity()+r*((rate-filter_.gyro_bias()).cross(profile_.camera_offset));
    if (height-std::abs(velocity[2])*duration/2.<profile_.camera_min_height) return false;
    std::vector<std::int64_t> indices(camera.rays.size());
    const auto& s=filter_.state;
    const auto count=pals_camera_indices(s.data(),s.data()+6,profile_.camera_rotation.val,
        profile_.camera_offset.val,camera.rays.front().val,camera.rays.size(),0.,
        profile_.camera_min_height,profile_.camera_max_floor_distance,indices.data());
    if (count<8) return false;
    // Grid centers are eight pixels from cell edges, leaving room for the local gradient window.
    using Candidate=std::pair<double,cv::Point2f>;
    std::vector<Candidate> candidates;
    candidates.reserve(count);
    for (int i=0;i<count;++i) {
        const auto& point=camera.centers[indices[i]];
        // The lower edge can contain the airframe and its shadow during liftoff.
        if (point.y>=.90*camera.height) continue;
        candidates.emplace_back(corner_strength(m.image,int(point.x),int(point.y)),point);
    }
    if (candidates.size()<8) return false;
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b){
        return a.first>b.first;
    });
    std::vector<cv::Point2f> points,back,forward;
    const auto track_count=std::min<std::size_t>(30,candidates.size());
    points.reserve(track_count);
    for (std::size_t i=0;i<track_count;++i) points.push_back(candidates[i].second);
    std::vector<unsigned char> found_back,found_forward; std::vector<float> error_back,error_forward;
    const cv::TermCriteria criteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01);
    cv::calcOpticalFlowPyrLK(m.image,m.previous,points,back,found_back,error_back,cv::Size(15,15),2,criteria,0,1.e-4);
    cv::calcOpticalFlowPyrLK(m.previous,m.image,back,forward,found_forward,error_forward,cv::Size(15,15),2,criteria,0,1.e-4);
    std::vector<cv::Point2d> current,previous;
    for (std::size_t i=0;i<points.size();++i) {
        if (found_back[i] && found_forward[i] && cv::norm(forward[i]-points[i])<=1.
            && error_back[i]<=15. && error_forward[i]<=15. && std::isfinite(back[i].x) && std::isfinite(back[i].y)
            && back[i].x>=0. && back[i].x<camera.width && back[i].y>=0. && back[i].y<camera.height) {
            current.emplace_back(points[i]); previous.emplace_back(back[i]);
        }
    }
    std::vector<cv::Point2d> selected_current,selected_previous;
    for (int i:spread(current.size(),24)) { selected_current.push_back(current[i]); selected_previous.push_back(previous[i]); }
    if (selected_current.size()<8) return false;
    const auto rays=camera.undistort(selected_current),previous_rays=camera.undistort(selected_previous);
    std::vector<Vec> midpoint; for (std::size_t i=0;i<rays.size();++i) midpoint.push_back((rays[i]+previous_rays[i])/2.);
    std::vector<double> predicted(2*rays.size()),jacobians(30*rays.size()); indices.resize(rays.size());
    const auto used=pals_camera_linearize(s.data(),s.data()+3,s.data()+6,s.data()+13,rate.val,
        profile_.camera_rotation.val,profile_.camera_offset.val,midpoint.front().val,midpoint.size(),0.,
        profile_.camera_min_height,profile_.camera_max_floor_distance,
        indices.data(),predicted.data(),jacobians.data());
    if (used<8) return false;
    std::vector<cv::Point2d> shifted_x=selected_previous,shifted_y=selected_previous;
    for (auto& p:shifted_x) p.x+=.01;
    for (auto& p:shifted_y) p.y+=.01;
    const auto rx=camera.undistort(shifted_x),ry=camera.undistort(shifted_y);
    std::vector<cv::Vec2d> residuals; std::vector<cv::Matx22d> noises;
    std::vector<double> residual_x,residual_y;
    const double pixel_rate_variance=std::pow(profile_.camera_pixel_stddev/duration,2);
    for (int i=0;i<used;++i) {
        const int n=indices[i];
        const Vec diff=(previous_rays[n]-rays[n])/duration,dx=(rx[n]-previous_rays[n])/.01,dy=(ry[n]-previous_rays[n])/.01;
        const cv::Matx22d j(dx[0],dy[0],dx[1],dy[1]);
        residuals.emplace_back(diff[0]-predicted[2*i],diff[1]-predicted[2*i+1]);
        residual_x.push_back(residuals.back()[0]); residual_y.push_back(residuals.back()[1]);
        noises.push_back(j*j.t()*pixel_rate_variance);
    }
    const cv::Vec2d center(median(residual_x),median(residual_y));
    // Preserve the flow difference between floor patches at different depths.
    std::vector<double> rows;
    rows.reserve(used);
    for (int i=0;i<used;++i) rows.push_back(selected_current[indices[i]].y);
    const double middle_row=median(rows);
    struct Band {
        int matches=0;
        cv::Mat information=cv::Mat::zeros(2,2,CV_64F);
        cv::Mat jacobian=cv::Mat::zeros(2,15,CV_64F);
        cv::Mat innovation=cv::Mat::zeros(2,1,CV_64F);
    };
    Band bands[2];
    for (int i=0;i<used;++i) {
        const auto& covariance=noises[i]; const cv::Vec2d delta=residuals[i]-center;
        const double determinant=cv::determinant(covariance);
        if (!std::isfinite(determinant) || determinant<=0.) return false;
        const auto inverse=covariance.inv();
        const double score=delta.dot(inverse*delta);
        if (!std::isfinite(score) || score>9.21) continue;
        Band& band=bands[rows[i]>middle_row ? 1 : 0];
        ++band.matches;
        const cv::Mat weight(inverse);
        band.information+=weight;
        band.jacobian+=weight*cv::Mat(2,15,CV_64F,jacobians.data()+30*i);
        band.innovation+=weight*cv::Mat(residuals[i]);
    }
    if (bands[0].matches+bands[1].matches<8) return false;
    const bool use_both=bands[0].matches>=4 && bands[1].matches>=4;
    if (!use_both) {
        bands[0].information+=bands[1].information;
        bands[0].jacobian+=bands[1].jacobian;
        bands[0].innovation+=bands[1].innovation;
    }
    const int size=use_both ? 4 : 2;
    cv::Mat h(size,15,CV_64F), innovation(size,1,CV_64F);
    cv::Mat noise=cv::Mat::zeros(size,size,CV_64F);
    for (int row=0;row<size;row+=2) {
        const Band& band=bands[row/2];
        const cv::Mat covariance=band.information.inv();
        const cv::Mat jacobian=covariance*band.jacobian;
        const cv::Mat residual=covariance*band.innovation;
        covariance.copyTo(noise(cv::Rect(row,row,2,2)));
        jacobian.copyTo(h.rowRange(row,row+2));
        residual.copyTo(innovation.rowRange(row,row+2));
    }
    const cv::Mat gyro_projection=h.colRange(12,15);
    noise+=gyro_projection*gyro_projection.t()*(.015*.015/duration);
    if (use_both) {
        // Both bands see the same climb. Allow correlated error along its image projection.
        constexpr double climb_model_stddev_m_s=.20;
        const cv::Mat climb=h.col(5);
        noise+=climb*climb.t()*(climb_model_stddev_m_s*climb_model_stddev_m_s);
    }
    return filter_.correct(innovation,h,noise,use_both ? 13.28 : 9.21);
}
Snapshot LiveEKF::snapshot() const {
    Snapshot s; s.initialized=origin_ns_!=0; s.origin_ns=origin_ns_; s.filter=filter_; s.delay=profile_.delay;
    s.range_trace=range_trace_;
    s.reference_valid=reference_valid_; s.fault=fault_;
    s.uwb_reference_valid=uwb_reference_valid_;
    s.uwb_late=uwb_late_; s.uwb_rejected=uwb_rejected_;
    s.floor_tilt_updates=floor_tilt_updates_;
    s.waiting_for_uwb=!s.initialized && rest_since_ &&
        (last_imu_ns_-rest_since_)/1.e9>=profile_.initial_rest_seconds;
    if (last_aid_.count("range")) s.range_aid=last_aid_.at("range");
    if (last_aid_.count("uwb")) s.uwb_aid=last_aid_.at("uwb");
    for (const char* name:{"camera","zero_velocity"})
        if (last_aid_.count(name)) s.horizontal_aid=std::max(s.horizontal_aid,last_aid_.at(name));
    if (takeoff_handoff_ && last_aid_.count("zero_velocity")) {
        // Bridge liftoff to camera tracking without refreshing the ground measurement.
        s.takeoff_deadline=std::min(last_aid_.at("zero_velocity")+1.,mode_at_-origin_ns_/1.e9+.5);
    }
    return s;
}
}
