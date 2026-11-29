#include "live_ekf.h"
#include <ros/ros.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Range.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/UInt32.h>
#include <pidrone_pkg/Mode.h>
#include <pidrone_pkg/IntegratedImu.h>
#include <pidrone_pkg/EkfVerticalNoiseTrace.h>
#include <pidrone_pkg/EkfVerticalPredictionTrace.h>
#include <pidrone_pkg/EkfVerticalTrace.h>
#include <pidrone_pkg/State.h>
#include <pidrone_pkg/UwbRanges.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace {
constexpr double high_vertical_accel_noise_scale=2.;
constexpr double high_vertical_accel_noise_stddev=pals::vertical_accel_noise_stddev*high_vertical_accel_noise_scale;
using Clock=std::chrono::steady_clock;
using Milliseconds=std::chrono::duration<double,std::milli>;

void numbers(XmlRpc::XmlRpcValue value,std::vector<double>& out) {
    if (value.getType()==XmlRpc::XmlRpcValue::TypeArray) {
        for (int i=0;i<value.size();++i) numbers(value[i],out);
    } else if (value.getType()==XmlRpc::XmlRpcValue::TypeDouble) out.push_back(static_cast<double>(value));
    else if (value.getType()==XmlRpc::XmlRpcValue::TypeInt) out.push_back(static_cast<int>(value));
    else throw std::invalid_argument("Calibration must contain numbers");
}
std::vector<double> parameter(ros::NodeHandle& node,const std::string& key,std::size_t count) {
    XmlRpc::XmlRpcValue value;
    if (!node.getParam("calibration/"+key,value)) throw std::invalid_argument("Missing calibration: "+key);
    std::vector<double> result; numbers(value,result);
    if (result.size()!=count) throw std::invalid_argument("Invalid calibration size: "+key);
    return result;
}
pals::Profile load_profile(ros::NodeHandle& node) {
    pals::Profile p{};
    p.acceleration_scale=parameter(node,"acceleration_m_s2_per_count",1)[0];
    p.gyro_scale=parameter(node,"gyro_rad_s_per_count",1)[0];
    p.delay=parameter(node,"fusion_delay_s",1)[0];
    node.param("calibration/camera_delay_s",p.camera_delay,0.);
    node.getParam("calibration/initial_rest_s",p.initial_rest_seconds);
    node.getParam("calibration/initial_uwb_fixes",p.initial_uwb_fixes);
    node.getParam("calibration/camera_min_height_m",p.camera_min_height);
    node.getParam("calibration/camera_max_floor_distance_m",p.camera_max_floor_distance);
    node.getParam("calibration/camera_pixel_stddev",p.camera_pixel_stddev);
    p.acceleration_offset=pals::Vec(parameter(node,"acceleration_offset_msp_counts",3).data());
    p.imu_rotation=pals::Rotation(parameter(node,"rotation_body_msp",9).data());
    p.range_offset=pals::Vec(parameter(node,"range_offset_body",3).data());
    p.range_beam=pals::Vec(parameter(node,"range_beam_body",3).data());
    p.camera_offset=pals::Vec(parameter(node,"camera_offset_body",3).data());
    p.uwb_offset=pals::Vec(parameter(node,"uwb_offset_body",3).data());
    p.camera_rotation=pals::Rotation(parameter(node,"rotation_body_camera",9).data());
    return p;
}
struct Event {
    enum Kind { IMU, RANGE, IMAGE, CAMERA, MODE, UWB, UWB_RANGES, KIND_COUNT } kind;
    double received;
    Clock::time_point enqueued;
    std::int64_t stamp=0;
    pals::Imu imu;
    pals::Vec force, rate;
    sensor_msgs::Range::ConstPtr range;
    sensor_msgs::CompressedImage::ConstPtr image;
    sensor_msgs::CameraInfo::ConstPtr camera;
    pidrone_pkg::Mode::ConstPtr mode;
    geometry_msgs::PoseWithCovarianceStamped::ConstPtr uwb;
    pidrone_pkg::UwbRanges::ConstPtr uwb_ranges;
};

class Node {
public:
    Node():private_("~"),profile_(load_profile(private_)),filter_(profile_) {
        private_.param<std::string>("body_frame",body_frame_,"pidrone_body");
        private_.param<std::string>("frame_id",frame_,"map");
        if (frame_.empty() || body_frame_.empty() || frame_==body_frame_)
            throw std::invalid_argument("Odometry requires distinct room and body frames");
        cv::setNumThreads(1);
        state_pub_=node_.advertise<pidrone_pkg::State>("pidrone/ekf/state",1);
        odom_pub_=node_.advertise<nav_msgs::Odometry>("pidrone/ekf/odometry",1);
        ready_pub_=node_.advertise<std_msgs::Bool>("pidrone/ekf/local_ready",1);
        status_pub_=node_.advertise<diagnostic_msgs::DiagnosticArray>("pidrone/ekf/status",1);
        trace_pub_=node_.advertise<pidrone_pkg::EkfVerticalTrace>("pidrone/ekf/vertical_trace",10);
        prediction_trace_pub_=node_.advertise<pidrone_pkg::EkfVerticalPredictionTrace>(
            "pidrone/ekf/vertical_prediction_trace",10);
        noise_trace_pub_=node_.advertise<pidrone_pkg::EkfVerticalNoiseTrace>(
            "pidrone/ekf/vertical_noise_trace",10);
        const auto transport=ros::TransportHints().tcpNoDelay();
        imu_sub_=node_.subscribe("pidrone/imu_integrated",100,&Node::imu,this,transport);
        range_sub_=node_.subscribe("pidrone/range",10,&Node::range,this,transport);
        image_sub_=node_.subscribe("raspicam_node/image/compressed",10,&Node::image,this,transport);
        camera_sub_=node_.subscribe("raspicam_node/camera_info",1,&Node::camera,this);
        mode_sub_=node_.subscribe("pidrone/mode",10,&Node::mode,this,transport);
        noise_setting_sub_=node_.subscribe("pidrone/desired/vertical_projection_accel_noise_stddev",1,
                                          &Node::set_vertical_projection_noise,this,transport);
        uwb_sub_=node_.subscribe("pidrone/ekf/uwb",10,&Node::uwb,this,transport);
        uwb_ranges_sub_=node_.subscribe("pidrone/ekf/uwb_ranges",10,&Node::uwb_ranges,this,transport);
        generation_sub_=node_.subscribe("pidrone/localization/generation",1,&Node::generation,this);
        timer_=node_.createWallTimer(ros::WallDuration(.05),&Node::watchdog,this);
        worker_=std::thread(&Node::work,this);
    }
    ~Node() {
        { std::lock_guard<std::mutex> lock(queue_mutex_); stopping_=true; }
        available_.notify_one(); worker_.join();
    }
private:
    ros::NodeHandle node_,private_;
    pals::Profile profile_;
    pals::LiveEKF filter_;
    ros::Publisher state_pub_,odom_pub_,ready_pub_,status_pub_,trace_pub_,prediction_trace_pub_,noise_trace_pub_;
    ros::Subscriber imu_sub_,range_sub_,image_sub_,camera_sub_,mode_sub_,uwb_sub_,uwb_ranges_sub_,generation_sub_,noise_setting_sub_;
    ros::WallTimer timer_;
    std::string body_frame_,frame_;
    std::thread worker_;
    std::mutex queue_mutex_,snapshot_mutex_;
    std::condition_variable available_;
    std::deque<Event> queue_;
    std::size_t peak_queue_depth_=0;
    struct WorkerTiming { double wait_ms=-1., work_ms=-1.; };
    std::array<WorkerTiming,Event::KIND_COUNT> worker_timing_{};
    bool stopping_=false;
    std::atomic<bool> failed_{false};
    std::atomic<bool> invalidate_uwb_{false};
    pals::Snapshot snapshot_;
    // Only the ROS callback thread owns the current-time IMU history and output.
    struct TimedImu { std::int64_t stamp; pals::Imu sample; pals::Vec rate; };
    std::deque<TimedImu> history_;
    std::deque<sensor_msgs::Range::ConstPtr> ranges_;
    std::int64_t last_range_stamp_=0;
    ros::Time raw_range_stamp_, raw_image_stamp_, raw_uwb_ranges_stamp_;
    std::int64_t last_imu_=0,last_published_=0;
    double max_imu_output_ms_=-1.;
    std::int64_t last_trace_stamp_=0;
    std::uint64_t last_trace_range_=0;
    std::uint32_t last_sequence_=0,last_sample_us_=0;
    struct VerticalProjection {
        pals::Filter estimate;
        pals::ProjectionTrace trace;
        std::array<double,2> output={};
        std::array<double,2> fast_output={};
        double imu_delta=0.;
    };
    pals::Filter last_output_;
    std::array<double,2> vertical_output_ = {};
    std::array<double,2> fast_vertical_output_ = {};
    cv::Vec2d horizontal_output_ = {};
    pals::Filter last_high_noise_output_;
    std::array<double,2> high_noise_vertical_output_ = {};
    std::array<double,2> high_noise_fast_vertical_output_ = {};
    std::int64_t last_high_noise_stamp_=0;
    ros::WallTime disarmed_at_;
    bool high_noise_selected_=false,high_noise_active_=false;
    bool ready_sent_=false,last_ready_=false;
    std::string last_ready_reason_;
    ros::WallTime ready_at_,status_at_;

    pals::Snapshot snapshot() {
        std::lock_guard<std::mutex> lock(snapshot_mutex_); return snapshot_;
    }
    void fail(const std::string& reason) {
        if (failed_.exchange(true)) return;
        { std::lock_guard<std::mutex> lock(snapshot_mutex_); snapshot_.fault=reason; }
        ROS_ERROR("EKF stopped: %s",reason.c_str());
    }
    void enqueue(Event event) {
        if (failed_) return;
        event.received=ros::Time::now().toSec();
        event.enqueued=Clock::now();
        bool full=false;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            full=queue_.size()>=256;
            if (!full) queue_.push_back(std::move(event));
            peak_queue_depth_=std::max(peak_queue_depth_,queue_.size());
        }
        if (full) fail("Input queue overflow; restart the EKF node");
        else available_.notify_one();
    }
    void range(const sensor_msgs::Range::ConstPtr& msg) {
        raw_range_stamp_=msg->header.stamp;
        const auto stamp=msg->header.stamp.toNSec();
        if (msg->header.stamp>ros::Time::now()) return;
        if (stamp>0 && stamp>static_cast<std::uint64_t>(last_range_stamp_)
            && pals::valid_range(msg->range,msg->min_range,msg->max_range)) {
            ranges_.push_back(msg); last_range_stamp_=stamp;
            while (ranges_.size()>pals::ProjectionTrace::max_ranges) ranges_.pop_front();
        }
        Event e; e.kind=Event::RANGE; e.range=msg; enqueue(e);
    }
    void image(const sensor_msgs::CompressedImage::ConstPtr& msg) {
        raw_image_stamp_=msg->header.stamp;
        Event e; e.kind=Event::IMAGE; e.image=msg; enqueue(e);
    }
    void camera(const sensor_msgs::CameraInfo::ConstPtr& msg) { Event e; e.kind=Event::CAMERA; e.camera=msg; enqueue(e); }
    void mode(const pidrone_pkg::Mode::ConstPtr& msg) {
        disarmed_at_=msg->mode=="DISARMED" ? ros::WallTime::now() : ros::WallTime();
        Event e; e.kind=Event::MODE; e.mode=msg; enqueue(e);
    }
    void set_vertical_projection_noise(const std_msgs::Float64::ConstPtr& msg) {
        if (msg->data!=pals::vertical_accel_noise_stddev && msg->data!=high_vertical_accel_noise_stddev) {
            ROS_WARN("Vertical projection noise must be %.2f or %.2f",pals::vertical_accel_noise_stddev,
                     high_vertical_accel_noise_stddev);
            return;
        }
        const auto now=ros::WallTime::now();
        if (disarmed_at_.isZero() || now<disarmed_at_ || (now-disarmed_at_).toSec()>.5) {
            ROS_WARN("Change vertical projection noise while disarmed");
            return;
        }
        const bool select_high=msg->data==high_vertical_accel_noise_stddev;
        if (select_high==high_noise_selected_) return;
        high_noise_selected_=select_high;
        ROS_INFO("Selected vertical projection acceleration noise %.2f",msg->data);
    }
    void uwb(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
        if (msg->header.frame_id!=frame_) { ROS_WARN_THROTTLE(5.,"Ignoring UWB in frame %s",msg->header.frame_id.c_str()); return; }
        if (msg->header.stamp>ros::Time::now()) return;
        Event e; e.kind=Event::UWB; e.uwb=msg; enqueue(e);
    }
    void uwb_ranges(const pidrone_pkg::UwbRanges::ConstPtr& msg) {
        const auto count=msg->distances.size();
        if (msg->header.frame_id!=frame_ || msg->header.stamp>ros::Time::now()
            || count<3 || count>4 || msg->positions.size()!=count || msg->anchor_ids.size()!=count) return;
        raw_uwb_ranges_stamp_=msg->header.stamp;
        Event e; e.kind=Event::UWB_RANGES; e.uwb_ranges=msg; enqueue(e);
    }
    void generation(const std_msgs::UInt32::ConstPtr& msg) {
        // Fusion increments the generation when the room layout or clock changes.
        if (msg->data) invalidate_uwb_=true;
    }
    void imu(const pidrone_pkg::IntegratedImu::ConstPtr& msg) {
        const std::int64_t stamp=msg->header.stamp.toNSec();
        if (stamp<=0 || stamp<=last_imu_) return;
        if (!msg->valid) {
            ROS_WARN_THROTTLE(1.,"FC reported an invalid IMU interval; skipping sample");
            return;
        }
        if (last_imu_ && (std::uint32_t(msg->sequence-last_sequence_)==0
            || std::uint32_t(msg->sequence-last_sequence_)>=0x80000000U
            || std::uint32_t(msg->sample_time_us-last_sample_us_)!=msg->integration_time_us)) {
            fail("Integrated IMU continuity lost; restart localization on the floor"); return;
        }
        pals::Imu sample; pals::Vec force,rate;
        try {
            sample=pals::calibrated_imu(last_imu_ ? (stamp-last_imu_)/1.e9 : msg->integration_time_us*1.e-6,
                pals::Quaternion(msg->delta_rotation[0],msg->delta_rotation[1],msg->delta_rotation[2],msg->delta_rotation[3]),
                pals::Vec(msg->delta_velocity[0],msg->delta_velocity[1],msg->delta_velocity[2]),profile_);
            sample.means(force,rate);
        } catch (const std::exception& error) { fail(error.what()); return; }
        last_sequence_=msg->sequence; last_sample_us_=msg->sample_time_us;
        auto s=snapshot();
        if (last_imu_ && (stamp-last_imu_)/1.e9>.2 && s.initialized) fail("IMU gap; restart the EKF node on the floor");
        last_imu_=stamp;
        history_.push_back({stamp,sample,rate});
        while (!history_.empty() && (stamp-history_.front().stamp)/1.e9>1.) history_.pop_front();
        Event e; e.kind=Event::IMU; e.stamp=stamp; e.imu=sample; e.force=force; e.rate=rate; enqueue(e);
        const auto output_begin=Clock::now();
        try { publish(s,stamp); }
        catch (const std::exception& error) { fail(error.what()); publish_ready(false,error.what(),s); }
        max_imu_output_ms_=std::max(max_imu_output_ms_,Milliseconds(Clock::now()-output_begin).count());
    }
    void publish_ready(bool value,const std::string& reason,const pals::Snapshot& s) {
        const ros::WallTime now=ros::WallTime::now();
        const bool changed=reason!=last_ready_reason_;
        if (changed) {
            ROS_INFO("EKF: %s",reason.c_str());
            last_ready_reason_=reason;
        }
        if (!ready_sent_ || value!=last_ready_ || (now-ready_at_).toSec()>=.05) {
            std_msgs::Bool msg; msg.data=value; ready_pub_.publish(msg);
            ready_sent_=true; last_ready_=value; ready_at_=now;
        }
        publish_status(value,reason,s,now,changed);
    }
    void publish_status(bool value,const std::string& reason,const pals::Snapshot& s,
                        const ros::WallTime& now,bool changed) noexcept {
        try {
            if (!status_pub_.getNumSubscribers() || (!changed && (now-status_at_).toSec()<.5)) return;
            diagnostic_msgs::DiagnosticArray output;
            output.header.stamp=ros::Time::now();
            diagnostic_msgs::DiagnosticStatus status;
            status.name="ekf_localization"; status.hardware_id="uwb+imu+tof+camera";
            status.level=value ? status.OK : status.WARN;
            status.message=reason;
            const double t=output.header.stamp.toSec();
            auto add_value=[&](const std::string& key,bool available,double value) {
                diagnostic_msgs::KeyValue field;
                field.key=key; field.value=available ? std::to_string(value) : "missing";
                status.values.push_back(field);
            };
            add_value("raw_range_age_s",!raw_range_stamp_.isZero(),t-raw_range_stamp_.toSec());
            add_value("imu_input_age_s",last_imu_>0,t-last_imu_/1.e9);
            add_value("camera_image_input_age_s",!raw_image_stamp_.isZero(),t-raw_image_stamp_.toSec());
            add_value("uwb_ranges_input_age_s",!raw_uwb_ranges_stamp_.isZero(),t-raw_uwb_ranges_stamp_.toSec());
            add_value("accepted_range_age_s",s.range_aid>=0.,t-s.origin_ns/1.e9-s.range_aid);
            add_value("accepted_uwb_age_s",s.uwb_aid>=0.,t-s.origin_ns/1.e9-s.uwb_aid);
            add_value("ekf_odometry_age_s",last_published_>0,t-last_published_/1.e9);
            add_value("active_vertical_accel_noise_stddev",last_published_>0,
                      high_noise_active_ ? high_vertical_accel_noise_stddev : pals::vertical_accel_noise_stddev);
            add_value("vertical_climb_rate_smoothing_s",last_published_>0,pals::velocity_output_time_constant);
            add_value("horizontal_velocity_smoothing_s",last_published_>0,pals::velocity_output_time_constant);
            add_value("fusion_horizon_lag_s",s.initialized,t-s.origin_ns/1.e9-s.filter.stamp-s.delay);
            add_value("imu_output_max_ms",max_imu_output_ms_>=0.,max_imu_output_ms_);
            max_imu_output_ms_=-1.;
            std::size_t depth,peak;
            double oldest=0.;
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                depth=queue_.size();
                peak=peak_queue_depth_;
                peak_queue_depth_=depth;
                if (depth) oldest=Milliseconds(Clock::now()-queue_.front().enqueued).count();
            }
            add_value("worker_queue_depth",true,depth);
            add_value("worker_queue_peak_depth",true,peak);
            add_value("worker_queue_oldest_ms",true,oldest);
            std::array<WorkerTiming,Event::KIND_COUNT> timing;
            {
                std::lock_guard<std::mutex> lock(snapshot_mutex_);
                timing=worker_timing_;
                worker_timing_={};
            }
            const std::pair<Event::Kind,const char*> measured[]={
                {Event::IMU,"imu"},{Event::RANGE,"tof"},{Event::IMAGE,"jpeg"},{Event::UWB_RANGES,"uwb_ranges"}};
            for (const auto& item:measured) {
                const auto& stats=timing[item.first];
                const std::string prefix="worker_"+std::string(item.second);
                add_value(prefix+"_wait_max_ms",stats.wait_ms>=0.,stats.wait_ms);
                add_value(prefix+"_work_max_ms",stats.work_ms>=0.,stats.work_ms);
            }
            diagnostic_msgs::KeyValue floor;
            floor.key="floor_tilt_updates"; floor.value=std::to_string(s.floor_tilt_updates);
            status.values.push_back(floor);
            diagnostic_msgs::KeyValue uwb;
            uwb.key="uwb_late_fixes"; uwb.value=std::to_string(s.uwb_late); status.values.push_back(uwb);
            uwb.key="uwb_rejected_fixes"; uwb.value=std::to_string(s.uwb_rejected); status.values.push_back(uwb);
            if (s.range_trace.sequence) {
                diagnostic_msgs::KeyValue field;
                field.key="last_range_correction";
                field.value=s.range_trace.accepted ? "accepted" : "rejected";
                status.values.push_back(field);
            }
            output.status.push_back(status);
            status_pub_.publish(output);
            status_at_=now;
        } catch (...) {}  // Diagnostics must not interrupt flight estimation.
    }
    void watchdog(const ros::WallTimerEvent&) {
        const auto s=snapshot(); std::string reason;
        const double now=ros::Time::now().toSec();
        const bool ready=s.ready(now,last_published_ ? last_output_ : s.filter,reason);
        const bool lagging=s.initialized && now-s.origin_ns/1.e9-s.filter.stamp>profile_.delay+.35;
        if (lagging && s.fault.empty()) reason="Delayed fusion is more than 0.35 seconds behind its horizon";
        publish_ready(!failed_ && ready && !lagging,reason,s);
    }
    void publish(const pals::Snapshot& s,std::int64_t stamp) {
        const double now=ros::Time::now().toSec(),age=now-stamp/1.e9;
        if (failed_ || !s.fault.empty() || !s.initialized || stamp<=last_published_
            || age<0. || age>.15 || !s.range_ready(now)) { watchdog(ros::WallTimerEvent()); return; }
        if ((stamp-s.origin_ns)/1.e9-s.filter.stamp>profile_.delay+.35) {
            publish_ready(false,"Delayed fusion is more than 0.35 seconds behind its horizon",s); return;
        }
        std::vector<pals::Imu> intervals;
        const double first=last_published_ ? std::min(s.filter.stamp,last_output_.stamp) : s.filter.stamp;
        for (const auto& raw:history_) {
            const double relative=(raw.stamp-s.origin_ns)/1.e9;
            if (relative>first) {
                auto sample=raw.sample; sample.stamp=relative; intervals.push_back(sample);
            }
        }
        std::vector<pals::RangeSample> ranges;
        const auto fused=s.origin_ns+std::llround(s.filter.stamp*1.e9);
        while (!ranges_.empty() && ranges_.front()->header.stamp.toNSec()<=static_cast<std::uint64_t>(fused))
            ranges_.pop_front();
        for (const auto& range:ranges_) {
            const auto ns=static_cast<std::int64_t>(range->header.stamp.toNSec());
            if (ns<=stamp) ranges.push_back({(ns-s.origin_ns)/1.e9,range->range,range->min_range,range->max_range});
        }
        // Rebuild from the delayed snapshot each time; projected corrections never feed it back.
        const bool trace_prediction=prediction_trace_pub_.getNumSubscribers()!=0;
        const bool trace_noise=noise_trace_pub_.getNumSubscribers()!=0;
        VerticalProjection standard;
        standard.estimate=s.filter;
        if (!standard.estimate.project(intervals,ranges,profile_,
                                       (trace_prediction || trace_noise) ? &standard.trace : nullptr)) {
            fail("Invalid output IMU interval or projection");
            publish_ready(false,"Invalid output IMU interval or projection",s); return;
        }
        const auto previous_stamp=last_published_;
        standard.output=vertical_output_;
        standard.fast_output=fast_vertical_output_;
        auto horizontal=horizontal_output_;
        if (!pals::track_motion_output(standard.estimate,previous_stamp ? &last_output_ : nullptr,intervals,
                                       standard.output,trace_prediction ? &standard.imu_delta : nullptr,
                                       &standard.fast_output,&horizontal)) {
            fail("Invalid motion output prediction");
            publish_ready(false,"Invalid motion output prediction",s); return;
        }
        VerticalProjection higher;
        double high_compute_s=0.;
        const bool using_high=high_noise_selected_ && project_high_noise(s,intervals,ranges,previous_stamp,
            trace_noise,trace_prediction,higher,high_compute_s);
        if (high_noise_selected_ && !using_high)
            ROS_WARN_THROTTLE(1.,"Vertical projection at %.2f failed; using %.2f",
                              high_vertical_accel_noise_stddev,pals::vertical_accel_noise_stddev);
        // The comparison changes only world-Z height and climb rate in the published state.
        const auto& active=using_high ? higher : standard;
        const auto& estimate=standard.estimate;
        const std::array<double,2> vertical={{active.output[0],active.fast_output[1]}};
        pals::Output output=pals::body_output(estimate,history_.back().rate);
        const double height_error=vertical[0]-estimate.state[2];
        const pals::Vec velocity_error=pals::rotation(output.quaternion).t()
            *pals::Vec(horizontal[0]-estimate.state[3],horizontal[1]-estimate.state[4],
                       vertical[1]-estimate.state[5]);
        output.velocity+=velocity_error;
        // Include output tracking error without changing the EKF covariance or readiness.
        output.pose_covariance[14]+=height_error*height_error;
        for (int i=0;i<3;++i) for (int j=0;j<3;++j)
            output.twist_covariance[6*i+j]+=velocity_error[i]*velocity_error[j];
        nav_msgs::Odometry odom;
        odom.header.stamp.fromNSec(stamp);
        odom.header.frame_id=frame_; odom.child_frame_id=body_frame_;
        auto& p=odom.pose.pose.position; p.x=estimate.state[0]; p.y=estimate.state[1]; p.z=vertical[0];
        auto& q=odom.pose.pose.orientation;
        q.x=output.quaternion[0]; q.y=output.quaternion[1]; q.z=output.quaternion[2]; q.w=output.quaternion[3];
        auto& v=odom.twist.twist.linear; v.x=output.velocity[0]; v.y=output.velocity[1]; v.z=output.velocity[2];
        auto& w=odom.twist.twist.angular; w.x=output.rate[0]; w.y=output.rate[1]; w.z=output.rate[2];
        std::copy(output.pose_covariance.begin(),output.pose_covariance.end(),odom.pose.covariance.begin());
        std::copy(output.twist_covariance.begin(),output.twist_covariance.end(),odom.twist.covariance.begin());
        const double after=ros::Time::now().toSec();
        if (failed_ || after-stamp/1.e9<0. || after-stamp/1.e9>.15 || !s.range_ready(after)) {
            watchdog(ros::WallTimerEvent()); return;
        }
        if (state_pub_.getNumSubscribers()) {
            pidrone_pkg::State state;
            state.header=odom.header; state.pose_with_covariance=odom.pose; state.twist_with_covariance=odom.twist;
            state_pub_.publish(state);
        }
        odom_pub_.publish(odom);
        last_output_=estimate; vertical_output_=standard.output; last_published_=stamp;
        fast_vertical_output_=standard.fast_output;
        horizontal_output_=horizontal;
        high_noise_active_=using_high;
        std::string reason; publish_ready(s.ready(after,estimate,reason),reason,s);
        publish_trace(s,active.estimate,vertical,stamp);
        if (trace_prediction) publish_prediction_trace(s,active,stamp);
        // Keep the diagnostic-only computation after publication in the baseline run.
        const bool have_high=using_high || (!high_noise_selected_ && trace_noise && project_high_noise(
            s,intervals,ranges,previous_stamp,true,false,higher,high_compute_s));
        if (have_high) {
            last_high_noise_output_=higher.estimate;
            high_noise_vertical_output_=higher.output;
            high_noise_fast_vertical_output_=higher.fast_output;
            last_high_noise_stamp_=stamp;
            if (trace_noise) publish_noise_trace(s,active,using_high ? standard : higher,
                                                 using_high,high_compute_s,stamp);
        }
    }
    bool project_high_noise(const pals::Snapshot& s,
            const std::vector<pals::Imu>& intervals,const std::vector<pals::RangeSample>& ranges,
            std::int64_t previous_stamp,bool trace_noise,bool trace_prediction,
            VerticalProjection& higher,double& compute_s) noexcept {
        try {
            const auto started=trace_noise ? ros::WallTime::now() : ros::WallTime();
            higher.estimate=s.filter;
            if (!higher.estimate.project(intervals,ranges,profile_,
                    (trace_noise || trace_prediction) ? &higher.trace : nullptr,high_vertical_accel_noise_scale))
                return false;
            const pals::Filter* previous=nullptr;
            if (previous_stamp && last_high_noise_stamp_==previous_stamp) {
                previous=&last_high_noise_output_;
                higher.output=high_noise_vertical_output_;
                higher.fast_output=high_noise_fast_vertical_output_;
            } else if (previous_stamp && high_noise_selected_) {
                // Resume smoothly from the published baseline after a failed candidate sample.
                previous=&last_output_;
                higher.output=vertical_output_;
                higher.fast_output=fast_vertical_output_;
            }
            if (!pals::track_motion_output(higher.estimate,previous,intervals,higher.output,
                                           trace_prediction ? &higher.imu_delta : nullptr,
                                           &higher.fast_output)) return false;
            if (trace_noise) compute_s=(ros::WallTime::now()-started).toSec();
            return true;
        } catch (...) { return false; }
    }
    void publish_noise_trace(const pals::Snapshot& s,const VerticalProjection& active,
            const VerticalProjection& shadow,bool using_high,double compute_s,std::int64_t stamp) noexcept {
        try {
            if (active.trace.range_count!=shadow.trace.range_count) return;
            pidrone_pkg::EkfVerticalNoiseTrace msg;
            msg.header.stamp.fromNSec(stamp);
            msg.header.frame_id=frame_;
            msg.fusion_stamp.fromNSec(s.origin_ns+std::llround(s.filter.stamp*1.e9));
            const double standard=pals::vertical_accel_noise_stddev;
            msg.active_vertical_accel_noise_stddev=using_high ? high_vertical_accel_noise_stddev : standard;
            msg.shadow_vertical_accel_noise_stddev=using_high ? standard : high_vertical_accel_noise_stddev;
            msg.active_projected_velocity=active.estimate.state[5];
            msg.shadow_projected_velocity=shadow.estimate.state[5];
            msg.active_output_height=active.output[0];
            msg.active_output_velocity=active.fast_output[1];
            msg.shadow_output_height=shadow.output[0];
            msg.shadow_output_velocity=shadow.fast_output[1];
            msg.shadow_compute_s=compute_s;
            for (std::size_t i=0;i<active.trace.range_count;++i) {
                const auto& current=active.trace.ranges[i];
                const auto& candidate=shadow.trace.ranges[i];
                ros::Time range_stamp;
                range_stamp.fromNSec(s.origin_ns+std::llround(current.stamp*1.e9));
                msg.range_stamps.push_back(range_stamp);
                msg.active_range_accepted.push_back(current.accepted);
                msg.shadow_range_accepted.push_back(candidate.accepted);
                msg.active_range_delta_velocities.push_back(current.velocity_delta);
                msg.shadow_range_delta_velocities.push_back(candidate.velocity_delta);
            }
            noise_trace_pub_.publish(msg);
        } catch (...) {}  // Diagnostics must not interrupt flight estimation.
    }
    void publish_prediction_trace(const pals::Snapshot& s,const VerticalProjection& active,
                                  std::int64_t stamp) noexcept {
        try {
            const auto& trace=active.trace;
            pidrone_pkg::EkfVerticalPredictionTrace msg;
            msg.header.stamp.fromNSec(stamp);
            msg.header.frame_id=frame_;
            msg.fusion_stamp.fromNSec(s.origin_ns+std::llround(s.filter.stamp*1.e9));
            msg.fusion_velocity=s.filter.state[5];
            msg.projected_velocity=active.estimate.state[5];
            msg.projection_imu_delta_velocity=trace.imu_velocity_delta;
            msg.projection_accel_bias_delta_velocity=trace.accel_bias_velocity_delta;
            for (std::size_t i=0;i<trace.range_count;++i) {
                const auto& range=trace.ranges[i];
                ros::Time range_stamp;
                range_stamp.fromNSec(s.origin_ns+std::llround(range.stamp*1.e9));
                msg.range_stamps.push_back(range_stamp);
                msg.range_accepted.push_back(range.accepted);
                msg.range_delta_velocities.push_back(range.velocity_delta);
            }
            msg.output_imu_delta_velocity=active.imu_delta;
            msg.output_height_100ms=active.output[0];
            msg.output_velocity_100ms=active.output[1];
            msg.output_height_50ms=active.fast_output[0];
            msg.output_velocity_50ms=active.fast_output[1];
            prediction_trace_pub_.publish(msg);
        } catch (...) {}  // Diagnostics must not interrupt flight estimation.
    }
    void publish_trace(const pals::Snapshot& s,const pals::Filter& projected,
                       const std::array<double,2>& output,std::int64_t stamp) noexcept {
        // Telemetry failure must not enter the estimator's fault/disarm path.
        try {
            if (!trace_pub_.getNumSubscribers() || (s.range_trace.sequence==last_trace_range_
                && stamp-last_trace_stamp_<100000000LL)) return;
            pidrone_pkg::EkfVerticalTrace msg;
            msg.header.stamp.fromNSec(stamp); msg.header.frame_id=frame_;
            msg.fusion_stamp.fromNSec(s.origin_ns+std::llround(s.filter.stamp*1.e9));
            const auto& r=s.range_trace;
            if (r.sequence) msg.range_stamp.fromNSec(s.origin_ns+std::llround(r.stamp*1.e9));
            msg.range_sequence=r.sequence; msg.range_accepted=r.accepted;
            msg.range_ground_reset=r.ground_reset; msg.range_innovation=r.innovation;
            msg.range_height_before=r.height_before; msg.range_height_after=r.height_after;
            msg.range_velocity_before=r.velocity_before; msg.range_velocity_after=r.velocity_after;
            msg.range_bias_up_before=r.bias_up_before; msg.range_bias_up_after=r.bias_up_after;
            msg.fusion_height=s.filter.state[2]; msg.fusion_velocity=s.filter.state[5];
            msg.accel_bias_up=(pals::rotation(s.filter.quaternion())*s.filter.acceleration_bias())[2];
            msg.projected_height=projected.state[2]; msg.projected_velocity=projected.state[5];
            msg.output_height=output[0]; msg.output_velocity=output[1];
            trace_pub_.publish(msg);
            last_trace_stamp_=stamp; last_trace_range_=r.sequence;
        } catch (...) {}
    }
    void work() {
        while (true) {
            Event e;
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                available_.wait(lock,[this]{ return stopping_ || !queue_.empty(); });
                if (stopping_) return;
                e=std::move(queue_.front()); queue_.pop_front();
            }
            if (failed_) continue;
            const auto started=Clock::now();
            try {
                if (invalidate_uwb_.exchange(false)) filter_.invalidate_uwb_reference();
                if (e.kind==Event::IMU) {
                    filter_.imu(e.stamp,e.imu,e.received,e.force,e.rate);
                } else if (e.kind==Event::RANGE) {
                    const auto& m=*e.range; filter_.range(m.header.stamp.toNSec(),m.range,m.min_range,m.max_range);
                } else if (e.kind==Event::IMAGE) filter_.image(e.image->header.stamp.toNSec(),e.image->data);
                else if (e.kind==Event::CAMERA) {
                    const auto& m=*e.camera;
                    filter_.camera(m.width,m.height,std::vector<double>(m.K.begin(),m.K.end()),m.D,m.distortion_model);
                } else if (e.kind==Event::UWB) {
                    const auto& m=*e.uwb;
                    filter_.uwb(m.header.stamp.toNSec(),m.pose.pose.position.x,m.pose.pose.position.y,
                                std::max(m.pose.covariance[0],m.pose.covariance[7]));
                } else if (e.kind==Event::UWB_RANGES) {
                    const auto& m=*e.uwb_ranges;
                    std::vector<pals::UwbRange> ranges;
                    ranges.reserve(m.distances.size());
                    for (std::size_t i=0;i<m.distances.size();++i) {
                        const auto& p=m.positions[i];
                        ranges.push_back({pals::Vec(p.x,p.y,p.z),m.distances[i]});
                    }
                    filter_.uwb_ranges(m.header.stamp.toNSec(),ranges);
                } else filter_.mode(e.mode->mode,e.received);
                const auto completed=filter_.snapshot();
                if (!completed.fault.empty()) { fail(completed.fault); continue; }
                const double work_ms=Milliseconds(Clock::now()-started).count();
                const double wait_ms=Milliseconds(started-e.enqueued).count();
                // Never hold this lock during tracking, fusion, or projection.
                std::lock_guard<std::mutex> lock(snapshot_mutex_);
                if (!failed_) snapshot_=completed;
                auto& timing=worker_timing_[e.kind];
                timing.wait_ms=std::max(timing.wait_ms,wait_ms);
                timing.work_ms=std::max(timing.work_ms,work_ms);
            } catch (const std::exception& error) { fail(error.what()); }
        }
    }
};
}
int main(int argc,char** argv) {
    ros::init(argc,argv,"ekf_localization");
    try { Node node; ros::spin(); }
    catch (const std::exception& error) { ROS_FATAL("EKF startup failed: %s",error.what()); return 1; }
    return 0;
}
