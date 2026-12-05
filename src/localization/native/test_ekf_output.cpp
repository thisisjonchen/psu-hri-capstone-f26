#include "live_ekf.h"
#include <gtest/gtest.h>
#include <algorithm>

namespace {
pals::Filter resting(double stamp, double height=.05) {
    pals::Filter f;
    f.initialize(0.,0.,.01,height,pals::Quaternion(0.,0.,0.,1.),pals::Vec(),pals::Vec());
    f.stamp=stamp;
    return f;
}
std::vector<pals::Imu> stationary_imu(double end, int count) {
    std::vector<pals::Imu> samples;
    for (int i=count-1;i>=0;--i)
        samples.push_back({end-i*.01,.01,pals::Quaternion(0.,0.,0.,1.),pals::Vec(0.,0.,.098)});
    return samples;
}
void feed_imu(pals::LiveEKF& filter,std::int64_t stamp,const pals::Imu& sample,double received) {
    pals::Vec force, rate;
    sample.means(force,rate);
    filter.imu(stamp,sample,received,force,rate);
}
pals::Profile startup_profile() {
    pals::Profile profile{};
    profile.acceleration_scale=profile.gyro_scale=1.;
    profile.imu_rotation=profile.camera_rotation=pals::Rotation::eye();
    profile.range_beam=pals::Vec(0.,0.,-1.);
    profile.delay=.15;
    return profile;
}
void ground_tick(pals::LiveEKF& filter,int i,bool valid_tof=true) {
    const auto ns=1000000000LL+i*10000000LL;
    filter.mode("DISARMED",i*.01);
    filter.range(ns,valid_tof ? .05 : -1.,0.,4.);
    feed_imu(filter,ns,{0.,.01,pals::Quaternion(0.,0.,0.,1.),pals::Vec(0.,0.,.098)},i*.01);
}
}

TEST(EkfOutput, ResumesAfterOutputGapWithoutRequiringExpiredHistory) {
    const auto previous=resting(1.);
    for (double gap:{.6,1.2,3.}) {
        // Fusion continued during the output pause; only the newest IMU history remains.
        auto estimate=resting(1.+gap-.3,.25);
        const auto intervals=stationary_imu(1.+gap,std::min(100,static_cast<int>(gap*100+.5)));
        ASSERT_TRUE(estimate.project(intervals));
        estimate.state[3]=.12; estimate.state[4]=-.09;
        std::array<double,2> vertical={{.05,-.2}}, fast=vertical;
        cv::Vec2d horizontal(.3,-.5);
        ASSERT_TRUE(pals::track_motion_output(estimate,&previous,intervals,vertical,nullptr,&fast,&horizontal));
        EXPECT_EQ(vertical,fast);
        EXPECT_NEAR(.25,vertical[0],1.e-9);
        EXPECT_NEAR(0.,vertical[1],1.e-9);
        EXPECT_EQ(cv::Vec2d(.12,-.09),horizontal);

        // The next sample resumes normal smoothing, without inventing climb from a height correction.
        const auto resumed=estimate;
        const auto next=stationary_imu(estimate.stamp+.01,1);
        ASSERT_TRUE(estimate.project(next));
        estimate.state[2]+=.1;
        ASSERT_TRUE(pals::track_motion_output(estimate,&resumed,next,vertical));
        EXPECT_GT(vertical[0],.25);
        EXPECT_LT(vertical[0],.35);
        EXPECT_NEAR(0.,vertical[1],1.e-9);
    }
}

TEST(EkfOutput, ShortGapPreservesSmoothingAndInvalidIntervalsStillFail) {
    const auto previous=resting(1.);
    auto estimate=previous;
    auto intervals=stationary_imu(1.02,2);
    ASSERT_TRUE(estimate.project(intervals));
    estimate.state[2]=.15;
    std::array<double,2> vertical={{.05,0.}};
    ASSERT_TRUE(pals::track_motion_output(estimate,&previous,intervals,vertical));
    EXPECT_GT(vertical[0],.05);
    EXPECT_LT(vertical[0],.15);
    EXPECT_NEAR(0.,vertical[1],1.e-9);
    intervals.front().duration=.005; // Missing half an IMU interval must not be hidden by recovery.
    EXPECT_FALSE(pals::track_motion_output(estimate,&previous,intervals,vertical));
}

TEST(EkfOutput, FasterClimbRateUsesTheSameImuIncrement) {
    const auto previous=resting(1.,.5);
    auto intervals=stationary_imu(1.02,2);
    intervals.back().delta_velocity[2]+=.02;
    auto projected=previous;
    ASSERT_TRUE(projected.project(intervals));
    projected.state[5]+=.1;  // The fresh EKF update changes the reference rate.
    std::array<double,2> slow={{.5,0.}}, fast=slow, baseline=slow;
    double imu_delta=0.;
    ASSERT_TRUE(pals::track_motion_output(projected,&previous,intervals,slow,&imu_delta,&fast));
    ASSERT_TRUE(pals::track_motion_output(projected,&previous,intervals,baseline));
    EXPECT_NEAR(imu_delta,.02,1.e-9);
    EXPECT_EQ(slow,baseline);
    EXPECT_GT(fast[1],slow[1]);
    EXPECT_LT(fast[1],projected.state[5]);
}

TEST(EkfOutput, HorizontalVelocityPassesImuMotionAndTracksCorrectionsAtClimbRateTimeConstant) {
    const auto previous=resting(1.,.5);
    std::array<double,2> vertical{}, fast{};
    cv::Vec2d horizontal(.3,-.5);
    ASSERT_TRUE(pals::track_motion_output(previous,nullptr,{},vertical,nullptr,&fast,&horizontal));
    EXPECT_EQ(cv::Vec2d(0.,0.),horizontal);

    auto imu=stationary_imu(1.01,1);
    imu.front().delta_velocity+=pals::Vec(.02,-.03,.04);
    auto moving=previous;
    ASSERT_TRUE(moving.project(imu));
    ASSERT_TRUE(pals::track_motion_output(moving,&previous,imu,vertical,nullptr,&fast,&horizontal));
    EXPECT_NEAR(.02,horizontal[0],1.e-9);
    EXPECT_NEAR(-.03,horizontal[1],1.e-9);
    EXPECT_NEAR(.04,fast[1],1.e-9);

    const auto next=stationary_imu(1.06,5);
    auto corrected=moving;
    ASSERT_TRUE(corrected.project(next));
    corrected.state[3]+=.08; corrected.state[4]-=.08; corrected.state[5]+=.08;
    ASSERT_TRUE(pals::track_motion_output(corrected,&moving,next,vertical,nullptr,&fast,&horizontal));
    const double applied=.08*(1.-std::exp(-1.));
    EXPECT_NEAR(.02+applied,horizontal[0],1.e-9);
    EXPECT_NEAR(-.03-applied,horizontal[1],1.e-9);
    EXPECT_NEAR(.04+applied,fast[1],1.e-9);
}

TEST(EkfOutput, RecoveryDoesNotMakeStaleRangeOrOutputReady) {
    pals::Snapshot s;
    s.initialized=true; s.origin_ns=1000000000LL; s.delay=.3;
    s.filter=resting(2.); s.range_aid=1.7; s.horizontal_aid=1.7;
    std::string reason;
    EXPECT_TRUE(s.ready(3.,s.filter,reason));
    EXPECT_FALSE(s.ready(3.6,s.filter,reason));
    s.range_aid=2.3; s.horizontal_aid=2.3;
    EXPECT_FALSE(s.ready(3.6,s.filter,reason));
    s.filter.stamp=2.6;
    EXPECT_FALSE(s.ready(3.59,s.filter,reason));
    s.filter.stamp=2.45;
    EXPECT_TRUE(s.ready(3.59,s.filter,reason));
    s.delay=.35;
    s.filter.stamp=2.97;
    EXPECT_FALSE(s.range_ready(3.97));  // Longer UWB horizon may not extend ToF expiry.
    s.filter.state[2]=std::numeric_limits<double>::quiet_NaN();
    std::array<double,2> vertical={{0.,0.}};
    EXPECT_FALSE(pals::track_motion_output(s.filter,nullptr,{},vertical));
}

TEST(EkfOutput, FreshProjectionCannotMakeLaggingFusionReady) {
    pals::Snapshot s;
    s.initialized=true; s.origin_ns=1000000000LL; s.delay=.15;
    s.filter=resting(2.,.75); s.range_aid=2.; s.horizontal_aid=2.;
    for (auto& value:s.filter.covariance) value*=.01;  // Converged, with valid navigation uncertainty.
    auto projected=s.filter;
    ASSERT_TRUE(projected.project(stationary_imu(2.472974,50)));
    std::string reason;
    // The recorded failure: output is only 53 ms old, but fusion is 376 ms late.
    EXPECT_TRUE(s.ready(3.472974,projected,reason));
    EXPECT_FALSE(s.ready(3.525613,projected,reason));
    EXPECT_EQ(reason,"Delayed fusion is more than 0.35 seconds behind its horizon");
    // Advancing the output timestamp alone cannot restore readiness.
    ASSERT_TRUE(projected.project(stationary_imu(2.522974,5)));
    EXPECT_FALSE(s.ready(3.525613,projected,reason));
    ASSERT_TRUE(s.filter.project(stationary_imu(2.12,20)));
    EXPECT_TRUE(s.ready(3.525613,projected,reason));
    EXPECT_EQ(reason,"Ready");
}

TEST(EkfOutput, FloorGravityCorrectsTiltAndPreservesHeadingAndMotion) {
    const pals::Quaternion heading(0.,0.,std::sin(.40),std::cos(.40));
    const pals::Quaternion roll(std::sin(.04),0.,0.,std::cos(.04));
    const pals::Quaternion pitch(0.,std::sin(.03),0.,std::cos(.03));
    pals::Filter f;
    f.initialize(2.4,-1.8,.01,.06,pals::product(pals::product(heading,pitch),roll),pals::Vec(),pals::Vec());
    f.state[3]=.03; f.state[4]=-.02;
    auto prior=f.state;
    const pals::Vec up(0.,0.,1.);
    ASSERT_TRUE(f.correct_floor_tilt(up*9.8));
    const auto r=pals::rotation(f.quaternion());
    EXPECT_LT(cv::norm(r.t()*up-up),.01);
    EXPECT_NEAR(std::atan2(r(1,0),r(0,0)),.80,1.e-12);
    for (int i=0;i<6;++i) EXPECT_NEAR(f.state[i],prior[i],1.e-12);
    cv::Mat eigenvalues;
    ASSERT_TRUE(cv::eigen(f.public_covariance(),eigenvalues));
    EXPECT_GE(eigenvalues.at<double>(14),-1.e-12);
}

TEST(EkfOutput, FloorGravityRequiresDisarmedRestAndFreshRange) {
    auto profile=startup_profile();
    profile.initial_rest_seconds=1.; profile.initial_uwb_fixes=3;
    pals::LiveEKF filter(profile);
    auto tick=[&](int i,const char* mode,bool range_valid) {
        const auto ns=1000000000LL+i*10000000LL;
        filter.mode(mode,i*.01);
        filter.range(ns,range_valid ? .05 : -1.,0.,4.);
        if (i%10==0) filter.uwb(ns,.4,-.2,.01);
        feed_imu(filter,ns,{0.,.01,pals::Quaternion(0.,0.,0.,1.),pals::Vec(0.,0.,.098)},i*.01);
    };
    for (int i=1;i<=230;++i) tick(i,"DISARMED",true);
    const auto first=filter.snapshot();
    ASSERT_TRUE(first.initialized);
    ASSERT_GT(first.floor_tilt_updates,0U);
    for (int i=231;i<=280;++i) tick(i,"ARMED",true);
    EXPECT_EQ(filter.snapshot().floor_tilt_updates,first.floor_tilt_updates);
    for (int i=281;i<=330;++i) tick(i,"FLYING",true);
    EXPECT_EQ(filter.snapshot().floor_tilt_updates,first.floor_tilt_updates);
    for (int i=331;i<=375;++i) tick(i,"DISARMED",false);
    EXPECT_EQ(filter.snapshot().floor_tilt_updates,first.floor_tilt_updates);
    for (int i=376;i<=495;++i) tick(i,"DISARMED",true);
    EXPECT_GT(filter.snapshot().floor_tilt_updates,first.floor_tilt_updates);
    EXPECT_TRUE(filter.snapshot().fault.empty());
}

TEST(EkfOutput, FreshRangeCorrectsProjectionWithoutChangingItsSeed) {
    pals::Profile profile{}; profile.range_beam=pals::Vec(0.,0.,-1.);
    const auto seed=resting(1.,.75);
    auto imu=stationary_imu(1.35,35);
    for (auto& sample:imu) sample.delta_velocity[2]+=.003;
    const std::vector<pals::RangeSample> ranges={{1.105,.75,0.,4.},{1.205,.75,0.,4.},{1.305,.75,0.,4.}};
    auto baseline=seed,corrected=seed,repeat=seed;
    pals::ProjectionTrace trace;
    ASSERT_TRUE(baseline.project(imu));
    ASSERT_TRUE(corrected.project(imu,ranges,profile));
    ASSERT_TRUE(repeat.project(imu,ranges,profile,&trace));
    EXPECT_LT(std::abs(corrected.state[2]-.75),std::abs(baseline.state[2]-.75));
    EXPECT_LT(std::abs(corrected.state[5]),std::abs(baseline.state[5]));
    EXPECT_EQ(corrected.state,repeat.state);
    EXPECT_EQ(corrected.covariance,repeat.covariance);
    ASSERT_EQ(trace.range_count,ranges.size());
    double tof_delta=0.;
    for (std::size_t i=0;i<trace.range_count;++i) {
        EXPECT_DOUBLE_EQ(trace.ranges[i].stamp,ranges[i].stamp);
        EXPECT_TRUE(trace.ranges[i].accepted);
        tof_delta+=trace.ranges[i].velocity_delta;
    }
    EXPECT_LT(tof_delta,0.);
    EXPECT_NEAR(trace.imu_velocity_delta+trace.accel_bias_velocity_delta+tof_delta,
                corrected.state[5]-seed.state[5],1.e-12);
    EXPECT_DOUBLE_EQ(seed.stamp,1.);
    EXPECT_DOUBLE_EQ(seed.state[2],.75);
    EXPECT_NEAR(corrected.stamp,1.35,1.e-12);
    cv::Mat p(15,15,CV_64F,corrected.covariance.data()),eigenvalues;
    ASSERT_TRUE(cv::eigen(p,eigenvalues));
    EXPECT_GE(eigenvalues.at<double>(14),-1.e-12);
}

TEST(EkfOutput, ShadowProcessNoiseChangesRangeCorrectionButNotImuCoasting) {
    pals::Profile profile{};
    profile.range_beam=pals::Vec(0.,0.,-1.);
    const auto seed=resting(1.,.75);
    auto imu=stationary_imu(1.35,35);
    for (auto& sample:imu) sample.delta_velocity[2]+=.003;
    auto active_coast=seed,shadow_coast=seed;
    ASSERT_TRUE(active_coast.project(imu,{},profile));
    ASSERT_TRUE(shadow_coast.project(imu,{},profile,nullptr,2.));
    EXPECT_EQ(active_coast.state,shadow_coast.state);
    EXPECT_GT(shadow_coast.covariance[16*5],active_coast.covariance[16*5]);
    EXPECT_DOUBLE_EQ(shadow_coast.covariance[16*3],active_coast.covariance[16*3]);

    // A fresh range after the gap carries more weight in the higher-noise arm.
    const std::vector<pals::RangeSample> resumed={{1.305,.75,0.,4.}};
    auto active=seed,shadow=seed;
    pals::ProjectionTrace active_trace,shadow_trace;
    ASSERT_TRUE(active.project(imu,resumed,profile,&active_trace));
    ASSERT_TRUE(shadow.project(imu,resumed,profile,&shadow_trace,2.));
    ASSERT_EQ(active_trace.range_count,1U);
    ASSERT_EQ(shadow_trace.range_count,1U);
    EXPECT_TRUE(active_trace.ranges[0].accepted);
    EXPECT_TRUE(shadow_trace.ranges[0].accepted);
    EXPECT_LT(shadow_trace.ranges[0].velocity_delta,active_trace.ranges[0].velocity_delta);
    EXPECT_LT(std::abs(shadow.state[5]),std::abs(active.state[5]));
    EXPECT_DOUBLE_EQ(seed.state[2],.75);
    EXPECT_DOUBLE_EQ(seed.state[5],0.);
}

TEST(EkfOutput, ProjectionTraceSeparatesGravityCorrectedImuAndAccelerometerBias) {
    pals::Profile profile{}; profile.range_beam=pals::Vec(0.,0.,-1.);
    auto filter=resting(1.,.75);
    filter.state[12]=.3;
    auto imu=stationary_imu(1.10,10);
    for (auto& sample:imu) sample.delta_velocity[2]+=.003;
    pals::ProjectionTrace trace;
    // The rejected measurement splits an IMU interval without correcting the state.
    ASSERT_TRUE(filter.project(imu,{{1.055,3.9,0.,4.}},profile,&trace));
    ASSERT_EQ(trace.range_count,1U);
    EXPECT_FALSE(trace.ranges[0].accepted);
    EXPECT_DOUBLE_EQ(trace.ranges[0].velocity_delta,0.);
    EXPECT_NEAR(trace.imu_velocity_delta,.03,1.e-12);
    EXPECT_NEAR(trace.accel_bias_velocity_delta,-.03,1.e-12);
    EXPECT_NEAR(filter.state[5],0.,1.e-12);
}

TEST(EkfOutput, ProjectionSkipsInvalidOldDuplicateAndFutureRanges) {
    pals::Profile profile{}; profile.range_beam=pals::Vec(0.,0.,-1.);
    const auto seed=resting(1.,.75);
    const auto imu=stationary_imu(1.3,30);
    auto baseline=seed,ignored=seed;
    ASSERT_TRUE(baseline.project(imu));
    ASSERT_TRUE(ignored.project(imu,{{.9,.4,0.,4.},{1.,.4,0.,4.},
        {1.1,std::numeric_limits<double>::quiet_NaN(),0.,4.},{1.2,5.,0.,4.},{1.4,.4,0.,4.}},profile));
    EXPECT_EQ(baseline.state,ignored.state);
    EXPECT_EQ(baseline.covariance,ignored.covariance);
    auto once=seed,duplicates=seed;
    ASSERT_TRUE(once.project(imu,{{1.105,.8,0.,4.}},profile));
    ASSERT_TRUE(duplicates.project(imu,{{1.105,.8,0.,4.},{1.105,.6,0.,4.},{1.04,.6,0.,4.}},profile));
    EXPECT_EQ(once.state,duplicates.state);
    EXPECT_EQ(once.covariance,duplicates.covariance);
    auto rebased=once;
    const auto next=stationary_imu(1.31,1);
    ASSERT_TRUE(once.project(next));
    ASSERT_TRUE(rebased.project(next,{{1.105,.8,0.,4.}},profile));
    EXPECT_EQ(once.state,rebased.state);
    EXPECT_EQ(once.covariance,rebased.covariance);
    auto rejected=seed;
    ASSERT_TRUE(rejected.project(imu,{{1.105,3.9,0.,4.}},profile));
    EXPECT_NEAR(rejected.state[2],.75,1.e-10);
    EXPECT_NEAR(rejected.state[5],0.,1.e-10);
}

TEST(EkfOutput, ProjectionUsesSharedRangeGeometryAndPreservesImuFailure) {
    pals::Profile profile{}; profile.range_beam=pals::Vec(0.,0.,-1.);
    profile.range_offset=pals::Vec(.03,0.,-.02);
    auto seed=resting(1.,.75);
    seed.state[7]=std::sin(.1); seed.state[9]=std::cos(.1);
    const auto imu=stationary_imu(1.1,10);
    auto expected=seed,actual=seed;
    ASSERT_TRUE(expected.project(imu));
    ASSERT_TRUE(expected.correct_range(.76,profile));
    ASSERT_TRUE(actual.project(imu,{{1.1,.76,0.,4.}},profile));
    EXPECT_EQ(expected.state,actual.state);
    EXPECT_EQ(expected.covariance,actual.covariance);
    auto broken=imu; broken.front().duration=.005;
    actual=seed;
    EXPECT_FALSE(actual.project(broken,{{1.105,.76,0.,4.}},profile));
    EXPECT_EQ(seed.state,actual.state);
    EXPECT_EQ(seed.covariance,actual.covariance);
}

TEST(EkfOutput, UwbRangesGateBadLinksAndCorrectOnlyRoomXYAtReportStamp) {
    auto profile=startup_profile();
    profile.uwb_offset=pals::Vec(0.,.038,0.);
    pals::LiveEKF filter(profile);
    for (int i=1;i<=900;++i) {
        ground_tick(filter,i);
        if (i%10==0) filter.uwb(1000000000LL+i*10000000LL,.4,-.2,.01);
        if (i==800) EXPECT_FALSE(filter.snapshot().initialized);
    }
    ASSERT_TRUE(filter.snapshot().initialized);
    const auto initialized=filter.snapshot().filter;
    // With the body facing +Y, its left-mounted tag is 3.8 cm toward map -X.
    EXPECT_NEAR(initialized.position()[0],.438,1.e-9);
    EXPECT_NEAR(initialized.position()[1],-.2,1.e-9);
    auto baseline=filter;
    const pals::Vec tag(.48,-.12,.05);
    std::vector<pals::UwbRange> ranges;
    for (const pals::Vec& anchor:{pals::Vec(-1.,-1.,0.),pals::Vec(2.,-1.,0.),
                                 pals::Vec(2.,1.,0.),pals::Vec(-1.,1.,0.)})
        ranges.push_back({anchor,cv::norm(tag-anchor)});
    const pals::Vec initial_tag(.4,-.2,.05);
    ranges[0].distance=cv::norm(initial_tag-ranges[0].anchor)+.57;
    auto inconsistent=ranges;
    inconsistent[2].distance=cv::norm(initial_tag-ranges[2].anchor)+.40;
    const std::int64_t fix_stamp=11000000000LL;
    for (int i=901;i<=1040;++i) {
        const auto ns=1000000000LL+i*10000000LL;
        if (i==950) filter.uwb(ns,.48,-.12,.01);
        // Use the three good links at the report time, 50 ms before packet arrival.
        if (i==1005) filter.uwb_ranges(fix_stamp,ranges);
        if (i==1006) filter.uwb_ranges(ns-200000000LL,ranges);
        if (i==1018) filter.uwb_ranges(ns,inconsistent);
        ground_tick(filter,i);
        ground_tick(baseline,i);
        if (i==1014) EXPECT_EQ(filter.snapshot().filter.state,baseline.snapshot().filter.state);
    }
    const auto result=filter.snapshot(), reference=baseline.snapshot();
    EXPECT_TRUE(result.fault.empty());
    EXPECT_NEAR(result.uwb_aid,(fix_stamp-result.origin_ns)/1.e9,1.e-12);
    EXPECT_EQ(result.uwb_late,1U);
    EXPECT_EQ(result.uwb_rejected,1U);
    EXPECT_GT(result.filter.position()[0],reference.filter.position()[0]);
    EXPECT_GT(result.filter.position()[1],reference.filter.position()[1]);
    for (std::size_t i=2;i<result.filter.state.size();++i)
        EXPECT_NEAR(result.filter.state[i],reference.filter.state[i],1.e-12);
}

TEST(EkfOutput, XyOnlyCorrectionPreservesUnobservedPublicCovariance) {
    pals::Filter filter;
    const pals::Quaternion tilt(0.,std::sin(.1),0.,std::cos(.1));
    filter.initialize(7.,-3.,.01,.75,tilt,pals::Vec(),pals::Vec());
    ASSERT_TRUE(filter.project(stationary_imu(.1,10)));
    const auto state=filter.state;
    const cv::Mat prior=filter.public_covariance();
    cv::Mat h=cv::Mat::zeros(2,15,CV_64F);
    h.at<double>(0,0)=h.at<double>(1,1)=1.;
    const auto lever=-pals::rotation(filter.quaternion())*pals::skew(pals::Vec(0.,.038,0.));
    for (int i=0;i<2;++i) for (int j=0;j<3;++j) h.at<double>(i,6+j)=lever(i,j);
    ASSERT_TRUE(filter.correct((cv::Mat_<double>(2,1)<<.2,.2),h,cv::Mat::eye(2,2,CV_64F)*.01,9.21,true));
    const cv::Mat posterior=filter.public_covariance();
    const cv::Range unobserved(2,15);
    EXPECT_LT(cv::norm(prior(unobserved,unobserved)-posterior(unobserved,unobserved),cv::NORM_INF),1.e-12);
    EXPECT_TRUE(std::equal(state.begin()+2,state.end(),filter.state.begin()+2));
    EXPECT_LT(posterior.at<double>(0,0),prior.at<double>(0,0));
    EXPECT_LT(posterior.at<double>(1,1),prior.at<double>(1,1));
    cv::Mat eigenvalues;
    ASSERT_TRUE(cv::eigen(posterior,eigenvalues));
    EXPECT_GE(eigenvalues.at<double>(14),-1.e-12);
}

TEST(EkfOutput, FullCorrectionRecentersCovarianceAfterPoseAndVelocityInjection) {
    using Error = cv::Vec<double,9>;
    auto rotate_by=[](const pals::Vec& angle,double scale) {
        const double norm=cv::norm(angle);
        const double half=norm*scale/2.;
        const double factor=norm>0. ? std::sin(half)/norm : scale/2.;
        return pals::rotation(pals::Quaternion(angle[0]*factor,angle[1]*factor,angle[2]*factor,std::cos(half)));
    };
    auto translation=[&](const pals::Vec& angle) {
        // Independently integrate the rotation along the exponential curve.
        constexpr int intervals=32;
        auto jacobian=rotate_by(angle,0.)+rotate_by(angle,1.);
        for (int i=1;i<intervals;++i)
            jacobian+=(i%2 ? 4. : 2.)*rotate_by(angle,double(i)/intervals);
        return jacobian*(1./(3.*intervals));
    };
    for (double scale:{0.,1.e-6,1.}) {
        SCOPED_TRACE(scale);
        const Error delta(.15,-.08,.12,-.04,.06,.08,.10*scale,-.06*scale,.09*scale);
        std::array<double,16> state{};
        state[9]=1.;
        std::array<double,225> covariance{};
        cv::Mat observation=cv::Mat::eye(9,15,CV_64F);
        cv::Mat innovation(9,1,CV_64F), noise=cv::Mat::zeros(9,9,CV_64F);
        cv::Mat before_reset=cv::Mat::zeros(9,9,CV_64F);
        for (int i=0;i<9;++i) {
            const double variance=.03+.008*i;
            covariance[16*i]=noise.at<double>(i,i)=variance;
            before_reset.at<double>(i,i)=variance/2.;
            innovation.at<double>(i)=2.*delta[i];
        }
        cv::Mat total(9,9,CV_64F);
        double nis=0.;
        ASSERT_EQ(0,pals_ekf_correct(state.data(),covariance.data(),innovation.ptr<double>(),
            observation.ptr<double>(),noise.ptr<double>(),9,9.21,0,total.ptr<double>(),&nis));
        const pals::Vec angle(delta.val+6);
        const auto nominal_rotation=rotate_by(angle,1.);
        const auto nominal_translation=translation(angle);
        auto relative_error=[&](const Error& perturbed) {
            const pals::Vec changed_angle(perturbed.val+6);
            const auto relative=rotate_by(changed_angle,1.)*nominal_rotation.t();
            const auto changed_translation=translation(changed_angle);
            const auto p=changed_translation*pals::Vec(perturbed.val)-relative*nominal_translation*pals::Vec(delta.val);
            const auto v=changed_translation*pals::Vec(perturbed.val+3)-relative*nominal_translation*pals::Vec(delta.val+3);
            return Error(p[0],p[1],p[2],v[0],v[1],v[2],.5*(relative(2,1)-relative(1,2)),
                         .5*(relative(0,2)-relative(2,0)),.5*(relative(1,0)-relative(0,1)));
        };
        cv::Mat jacobian(9,9,CV_64F);
        constexpr double step=1.e-6;
        for (int j=0;j<9;++j) {
            auto plus=delta, minus=delta;
            plus[j]+=step; minus[j]-=step;
            const auto derivative=(relative_error(plus)-relative_error(minus))*(.5/step);
            for (int i=0;i<9;++i) jacobian.at<double>(i,j)=derivative[i];
        }
        const cv::Mat expected=jacobian*before_reset*jacobian.t();
        const cv::Mat posterior(15,15,CV_64F,covariance.data());
        EXPECT_LT(cv::norm(expected-posterior(cv::Rect(0,0,9,9)),cv::NORM_INF),1.e-8);
    }
}

TEST(EkfOutput, WaitsForEnoughRecentUwbFixesAndStartsWhenTheyArrive) {
    pals::LiveEKF filter(startup_profile());
    const int first_tof_tick=1301, first_late_fix=2500, last_fix=first_late_fix+390;
    for (int i=1;i<first_tof_tick;++i) ground_tick(filter,i,false);
    EXPECT_FALSE(filter.snapshot().initialized);
    for (int i=first_tof_tick;i<last_fix;++i) {
        const auto ns=1000000000LL+i*10000000LL;
        // Old fixes and duplicate stamps must not complete a later startup window.
        if (i%10==0 && i<=1500) filter.uwb(ns,2.,3.,.01);
        if (i%10==0 && i>=first_late_fix) {
            filter.uwb(ns,.4,-.2,.01);
            filter.uwb(ns,2.,3.,.01);
        }
        ground_tick(filter,i);
    }
    const auto waiting=filter.snapshot();
    ASSERT_FALSE(waiting.initialized);
    std::string reason;
    EXPECT_FALSE(waiting.ready(1.+(last_fix-1)*.01,waiting.filter,reason));
    EXPECT_EQ(reason,"Initializing: waiting for enough valid UWB fixes");
    filter.uwb(1000000000LL+last_fix*10000000LL,.4,-.2,.01);
    ground_tick(filter,last_fix);
    const auto initialized=filter.snapshot();
    ASSERT_TRUE(initialized.initialized);
    EXPECT_NEAR(initialized.filter.position()[0],.4,1.e-9);
    EXPECT_NEAR(initialized.filter.position()[1],-.2,1.e-9);
    EXPECT_NEAR(initialized.filter.position()[2],.05,1.e-9);

    const int last_tick=last_fix+599;
    for (int i=last_fix+1;i<=last_tick;++i) ground_tick(filter,i);
    const auto result=filter.snapshot();
    const double now=1.+last_tick*.01;
    auto projected=result.filter;
    ASSERT_TRUE(projected.project(stationary_imu(now-result.origin_ns/1.e9,50)));
    EXPECT_TRUE(result.ready(now,projected,reason));
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc,argv);
    return RUN_ALL_TESTS();
}
