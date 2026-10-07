#include "tracking.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace demo;

// Regressions exercise actual trajectories, not covariance implementation details.
// Gravity cannot distinguish slow yaw from gyro bias; once startup calibration
// ends, a later constant yaw must not be learned as a new zero-rate bias.
int main() {
    int failures = 0;
    const auto check = [&](bool ok, const std::string& name, double value = 0) {
        std::cout << (ok ? "PASS " : "FAIL ") << name << " value=" << value << '\n';
        if (!ok) ++failures;
    };
    constexpr double step = 0.002;
    const Vec3 stationary_accel_imu(-1, 0, 0);
    {
        PoseTracker tracker;
        double t = 10;
        for (int i = 0; i < 1600; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        const auto start = tracker.poseAt(t - step).q;
        constexpr double rate = 0.08; // 4.58 degrees/s: deliberate slow head pan.
        constexpr int samples = 10000;
        for (int i = 0; i < samples; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3(rate, 0, 0));
        const auto actual = tracker.poseAt(t - step).q;
        const auto expected = start * Quat(Eigen::AngleAxisd(samples * step * rate, Vec3::UnitY()));
        const double error = actual.angularDistance(expected);
        check(error < 0.03, "slow yaw remains observable after stationary startup", error);
        check(std::abs(tracker.stats().bias.y()) < 0.005,
              "real yaw is not absorbed into bias", tracker.stats().bias.y());
    }
    {
        PoseTracker tracker;
        double t = 50;
        constexpr double bias = 0.03; // Representative fixed gyro zero offset.
        for (int i = 0; i < 2000; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3(bias, 0, 0));
        check(std::abs(tracker.stats().bias.y() - bias) < 0.003,
              "known stationary startup converges gyro bias within four seconds",
              tracker.stats().bias.y());
    }
    {
        PoseTracker tracker;
        double t = 100;
        for (int i = 0; i < 1600; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        for (int i = 0; i < 250; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3(0.7, 0, 0));
        const auto before = tracker.poseAt(t - step);
        tracker.update(t + 1, stationary_accel_imu, Vec3(0.7, 0, 0));
        const auto after = tracker.poseAt(t + 1);
        check(before.q.angularDistance(after.q) < 0.01,
              "serial outage does not integrate stale angular velocity",
              before.q.angularDistance(after.q));
        const auto count = tracker.stats().samples;
        tracker.update(t, stationary_accel_imu, Vec3(3, 0, 0));
        check(tracker.stats().samples == count, "old timestamp is ignored");
        tracker.update(t + 2, Vec3(std::numeric_limits<double>::quiet_NaN(), 0, 0), Vec3::Zero());
        check(tracker.stats().samples == count, "non-finite IMU sample is ignored");
        bool available = true;
        tracker.poseAt(t - 0.2, &available);
        check(!available, "history across serial outage is unavailable");
        tracker.poseAt(t + 1.5, &available);
        check(!available, "forecast beyond 100 ms is unavailable");
        available = true;
        const auto invalid_query = tracker.poseAt(std::numeric_limits<double>::quiet_NaN(), &available);
        check(!available && invalid_query.q.coeffs().allFinite(),
              "non-finite pose query is safely rejected");
        check(std::abs(after.q.norm() - 1) < 1e-9, "quaternion remains normalized", after.q.norm());
    }
    {
        PoseTracker tracker;
        double t = 150;
        for (int i = 0; i < 1600; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        Quat truth = Quat::Identity();
        const Vec3 rate_camera(0.6, 0.3, 0.1);
        const Vec3 lever_arm(0, 0.022, -0.015);
        for (int i = 0; i < 800; ++i, t += step) {
            truth = (truth * rotationVector(rate_camera * step)).normalized();
            const Vec3 accel_camera = truth.conjugate() * Vec3(0, -1, 0) +
                rate_camera.cross(rate_camera.cross(lever_arm)) / 9.80665;
            // This mounting rotation is its own inverse.
            tracker.update(t, imuToCamera(accel_camera), imuToCamera(rate_camera));
        }
        const double error = tracker.poseAt(t - step).q.angularDistance(truth);
        check(error < 0.01, "mixed-axis motion agrees with rotating gravity and lever arm", error);
    }
    // Host propagation must use sensor timestamps, not an assumed 500 Hz tick.
    for (const int hz : {500, 1000, 2000}) {
        PoseTracker tracker;
        const double dt = 1.0 / hz;
        double t = 200;
        for (int i = 0; i < 3 * hz; ++i, t += dt)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        Quat truth = Quat::Identity();
        const Vec3 rate(0.6, 0.3, 0.1), lever(0, 0.022, -0.015);
        for (int i = 0; i < 2 * hz; ++i, t += dt) {
            truth = (truth * rotationVector(rate * dt)).normalized();
            Vec3 force = truth.conjugate() * Vec3(0, -1, 0) +
                rate.cross(rate.cross(lever)) / 9.80665;
            tracker.update(t, imuToCamera(force), imuToCamera(rate));
        }
        double error = tracker.poseAt(t - dt).q.angularDistance(truth);
        check(error < 0.01, "timestamp-driven mixed-axis integration at " + std::to_string(hz) + " Hz", error);
        auto future = tracker.poseAt(t - dt + .008);
        check(future.q.angularDistance((truth * rotationVector(rate * .008)).normalized()) < .01,
              "display prediction independent of IMU sampling rate " + std::to_string(hz));
    }
    // Abrupt gestures used to expose the velocity smoother's ~20 ms response
    // and post-stop overshoot. Compare every sample against a trajectory whose
    // current rate continues over the short display horizon (no future oracle).
    for (const int hz : {500, 1000, 2000}) {
        PoseTracker tracker;
        double t = 300, dt = 1.0 / hz;
        for (int i = 0; i < 3 * hz; ++i) {
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
            t += dt;
        }
        Quat truth = Quat::Identity();
        double maxError = 0;
        for (double rate : {3.0, 0.0, 3.0, -3.0, 0.0}) {
            for (int i = 0; i < hz / 10; ++i) {
                // Alternating sample spacing also catches fixed-tick forecasts.
                const double interval = dt * (i % 2 ? 1.2 : 0.8);
                const double sampleTime = t - dt + interval;
                truth = (truth * rotationVector(Vec3(0, rate * interval, 0))).normalized();
                // Out-of-gate specific force isolates gyro propagation from
                // gravity updates during this deliberately discontinuous motion.
                tracker.update(sampleTime, Vec3(3, 0, 0), Vec3(rate, 0, 0));
                for (double horizon : {0.008, 0.016}) {
                    const auto expected = truth * rotationVector(Vec3(0, rate * horizon, 0));
                    maxError = std::max(maxError,
                        tracker.poseAt(sampleTime + horizon).q.angularDistance(expected));
                }
                t = sampleTime + dt;
            }
        }
        check(maxError < 0.0005,
              "start stop and reversal forecast at " + std::to_string(hz) + " Hz", maxError);
    }
    {
        PoseTracker tracker;
        double t = 400;
        for (int i = 0; i < 1500; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        double angle = 0, maxError = 0;
        constexpr double acceleration = 5, horizon = 0.008;
        for (int i = 1; i <= 100; ++i, t += step) {
            const double rate = acceleration * i * step;
            angle += rate * step;
            tracker.update(t, Vec3(3, 0, 0), Vec3(rate, 0, 0));
            const auto expected = rotationVector(Vec3(0,
                angle + rate * horizon + 0.5 * acceleration * horizon * horizon, 0));
            maxError = std::max(maxError, tracker.poseAt(t + horizon).q.angularDistance(expected));
        }
        check(maxError < 0.0002, "smooth acceleration has bounded short-horizon error", maxError);
    }
    {
        PoseTracker tracker;
        double t = 500, maxJitter = 0;
        for (int i = 0; i < 1500; ++i, t += step)
            tracker.update(t, stationary_accel_imu, Vec3::Zero());
        for (int i = 0; i < 500; ++i, t += step) {
            const Vec3 noise = Vec3(0.01, -0.01, 0.01) * (i % 2 ? -1 : 1);
            tracker.update(t, Vec3(3, 0, 0), noise);
            maxJitter = std::max(maxJitter, tracker.poseAt(t + 0.016).q.angularDistance(Quat::Identity()));
        }
        check(maxJitter < 0.0005, "bounded sample noise keeps predicted angular jitter small", maxJitter);
    }
    // Relative attitude must remove the source pose in the correct order. A
    // nonzero initial orientation and noncommuting body turns expose direction
    // mistakes that an identity pose or single-axis trajectory would hide.
    {
        PoseTracker tracker;
        const Quat initial(Eigen::AngleAxisd(0.35,Vec3::UnitX()));
        const double start=550;
        tracker.update(start,imuToCamera(initial.conjugate()*Vec3(0,-1,0)),Vec3::Zero());
        struct TruthSample {double time; Quat q;};
        std::vector<TruthSample> truth{{start,initial}};
        double maxError=0,maxHistoryError=0;
        bool allAvailable=true;
        const Vec3 rates[]={{3,0,0},{0,-2,0},{0,0,4},{0,0,0},{0,0,-4},{1,2,-1}};
        for(const auto& rate:rates) {
            for(int i=0;i<200;++i) {
                const double dt=i%2?0.0012:0.0008;
                const double t=truth.back().time+dt;
                const Vec3 axis=rate.norm()>0?rate.normalized():Vec3::UnitX();
                const Quat next=(truth.back().q*Quat(Eigen::AngleAxisd(rate.norm()*dt,axis))).normalized();
                truth.push_back({t,next});
                tracker.update(t,Vec3(3,0,0),imuToCamera(rate));
                // Whole-interval forecast includes multiple rotation axes and
                // the source's nonzero world pose. Repeated queries must not
                // carry state over from the velocity mode's cached operator.
                bool available=false;
                const auto actual=tracker.relativeAttitude(start,t+0.008,&available);
                const Quat expected=initial.conjugate()*next*
                    Quat(Eigen::AngleAxisd(rate.norm()*0.008,axis));
                allAvailable=allAvailable&&available;
                maxError=std::max(maxError,Quat(actual).angularDistance(expected));
                tracker.relativeVelocityFlow(start,t+0.008);
                if(truth.size()>20 && i%13==0) {
                    const size_t a=truth.size()-17,b=truth.size()-3;
                    const double source=truth[a].time*0.65+truth[a+1].time*0.35;
                    const double target=truth[b].time*0.6+truth[b+1].time*0.4;
                    const Quat expectedPast=truth[a].q.slerp(0.35,truth[a+1].q).conjugate()*
                        truth[b].q.slerp(0.4,truth[b+1].q);
                    const auto past=tracker.relativeAttitude(source,target,&available);
                    allAvailable=allAvailable&&available;
                    maxHistoryError=std::max(maxHistoryError,Quat(past).angularDistance(expectedPast));
                }
            }
        }
        check(allAvailable,"attitude mode has source history and short display forecast");
        check(maxError<1e-9,"source-relative attitude direction on noncommuting turns",maxError);
        check(maxHistoryError<1e-9,"attitude source and target use fractional timestamp interpolation",maxHistoryError);
        const double last=truth.back().time;
        const auto reject=[&](double source,double target,const std::string& name) {
            bool available=true;
            const auto result=tracker.relativeAttitude(source,target,&available);
            check(!available && (result-Eigen::Matrix3d::Identity()).norm()==0,name);
        };
        reject(start-0.001,last,"attitude rejects missing source history");
        reject(last,last+0.1001,"attitude rejects forecast beyond 100 ms");
        reject(last,last-0.001,"attitude rejects reversed interval");
        reject(std::numeric_limits<double>::quiet_NaN(),last,"attitude rejects non-finite source time");
        reject(start,std::numeric_limits<double>::infinity(),"attitude rejects non-finite target time");
        bool available=false;
        const auto same=tracker.relativeAttitude(last,last,&available);
        check(available && (same-Eigen::Matrix3d::Identity()).norm()<1e-12,
              "same source and display time gives identity attitude");
        tracker.update(last+0.5,Vec3(3,0,0),Vec3::Zero());
        reject(last,last+0.5,"attitude rejects source across serial outage");
        tracker.resetHistory();
        reject(last+0.5,last+0.508,"attitude rejects old clock epoch after reset");
    }
    // Velocity mode evolves the spherical velocity field without EKF attitude.
    // The independent oracle uses exact rotations solely to check that flow.
    {
        const Vec3 rate(12, -20, 25), direction=Vec3(0.2, -0.3, 1).normalized();
        const auto flow=sphericalVelocityStep(rate, 0.1);
        const auto truth=Quat(Eigen::AngleAxisd(rate.norm()*0.1, rate.normalized()));
        check((flow*direction-truth*direction).norm()<0.00003,
              "sphere velocity integration stays accurate at extreme gyro rate",
              (flow*direction-truth*direction).norm());
        check((flow.transpose()*flow-Eigen::Matrix3d::Identity()).norm()<1e-11,
              "midpoint velocity flow preserves spherical radius",
              (flow.transpose()*flow-Eigen::Matrix3d::Identity()).norm());
        check(((flow*(direction*0.3)).normalized()-(flow*(direction*4.0)).normalized()).norm()<1e-12,
              "sphere radius cancels in camera ray projection");
        check((sphericalVelocityStep(Vec3(0,1,0),0.02)*Vec3::UnitZ()).x()>0,
              "positive yaw samples to the right in source camera");
    }
    for(const int hz : {500,1000,2000}) {
        PoseTracker tracker;
        double t=600, dt=1.0/hz;
        for(int i=0;i<3*hz;++i,t+=dt) tracker.update(t,stationary_accel_imu,Vec3::Zero());
        struct TruthSample {double time; Quat q;};
        std::vector<TruthSample> truth{{t-dt,Quat::Identity()}};
        double maxError=0,maxHistoryError=0,maxCacheError=0;
        bool allAvailable=true;
        // This oracle integrates the publicly exposed KF rate estimate using
        // exact rotations. Filter response to the raw trajectory is tested
        // separately below: numerical integration must not hide filter lag.
        // Noncommuting rates also expose reversed multiplication order and
        // incorrectly extrapolating the current rate over measured history.
        const Vec3 rates[]={{3,0,0},{0,-2,0},{0,0,4},{0,0,0},{0,0,-4},{1,2,-1}};
        for(const auto& rate:rates) {
            for(int i=0;i<hz/10;++i) {
                const double interval=dt*(i%2?1.2:0.8);
                t=truth.back().time+interval;
                tracker.update(t,Vec3(3,0,0),imuToCamera(rate));
                const Vec3 estimate=tracker.latestEstimatedOmega();
                const Vec3 axis=estimate.norm()>0?estimate.normalized():Vec3::UnitX();
                const Quat next=(truth.back().q*Quat(Eigen::AngleAxisd(estimate.norm()*interval,axis))).normalized();
                truth.push_back({t,next});
                // Keep an anchor for several displays, then replace it with a
                // new camera frame; both cached and fresh paths must agree.
                const size_t anchor=(truth.size()-1)/37*37;
                bool available=false;
                const auto flow=tracker.relativeVelocityFlow(truth[anchor].time,t+0.016,&available);
                allAvailable=allAvailable&&available;
                const Quat expected=truth[anchor].q.conjugate()*next*
                    Quat(Eigen::AngleAxisd(estimate.norm()*0.016,axis));
                maxError=std::max(maxError,Quat(flow).angularDistance(expected));
                if(truth.size()>10 && i%13==0) {
                    const size_t a=truth.size()-9,b=truth.size()-3;
                    const double source=truth[a].time*0.65+truth[a+1].time*0.35;
                    const double target=truth[b].time*0.6+truth[b+1].time*0.4;
                    const Quat expectedPast=truth[a].q.slerp(0.35,truth[a+1].q).conjugate()*
                        truth[b].q.slerp(0.4,truth[b+1].q);
                    const auto pastFlow=tracker.relativeVelocityFlow(source,target,&available);
                    allAvailable=allAvailable&&available;
                    maxHistoryError=std::max(maxHistoryError,Quat(pastFlow).angularDistance(expectedPast));
                    // The past query changes the cache source. Rebuilding the
                    // original source must produce the same measured prefix
                    // and must use the newest estimate for the future segment.
                    const auto fresh=tracker.relativeVelocityFlow(truth[anchor].time,t+0.016,&available);
                    allAvailable=allAvailable&&available;
                    maxCacheError=std::max(maxCacheError,(fresh-flow).norm());
                }
            }
        }
        check(allAvailable,"source-relative velocity history available at "+std::to_string(hz)+" Hz");
        check(maxError<0.00001,"noncommuting estimated-rate velocity integration at "+std::to_string(hz)+" Hz",maxError);
        check(maxHistoryError<0.00001,"fractional timestamp estimated-rate flow at "+std::to_string(hz)+" Hz",maxHistoryError);
        check(maxCacheError<1e-11,"cached and rebuilt estimated-rate flow agree at "+std::to_string(hz)+" Hz",maxCacheError);
    }
    // Assess the estimator separately from velocity integration. A smoothed
    // estimate intentionally differs from a raw gyro step, so report its
    // response time rather than weakening the exact integration oracle above.
    for(const int hz : {500,1000,2000}) {
        PoseTracker tracker;
        const double dt=1.0/hz;
        double t=650;
        for(int i=0;i<3*hz;++i,t+=dt) tracker.update(t,stationary_accel_imu,Vec3::Zero());
        const Vec3 rate(0.6,-0.3,0.15);
        for(int i=0;i<hz;++i,t+=dt) tracker.update(t,Vec3(3,0,0),imuToCamera(rate));
        check((tracker.latestEstimatedOmega()-rate).norm()<1e-7,
              "rate KF converges to constant angular velocity at "+std::to_string(hz)+" Hz",
              (tracker.latestEstimatedOmega()-rate).norm());
        uint32_t random=0x51ab739d;
        const auto noise=[&]() {
            random^=random<<13; random^=random>>17; random^=random<<5;
            return 0.04*(2.0*double(random)/double(UINT32_MAX)-1.0);
        };
        double measuredEnergy=0,estimatedEnergy=0;
        for(int i=0;i<hz;++i,t+=dt) {
            const Vec3 disturbance(noise(),noise(),noise());
            tracker.update(t,Vec3(3,0,0),imuToCamera(rate+disturbance));
            measuredEnergy+=disturbance.squaredNorm();
            estimatedEnergy+=(tracker.latestEstimatedOmega()-rate).squaredNorm();
        }
        const double noiseRatio=std::sqrt(estimatedEnergy/measuredEnergy);
        check(noiseRatio<0.5,
              "rate KF attenuates deterministic broadband gyro noise at "+std::to_string(hz)+" Hz",noiseRatio);
        tracker.resetHistory();
        for(int i=0;i<3*hz;++i,t+=dt) tracker.update(t,stationary_accel_imu,Vec3::Zero());
        double t50=-1,t90=-1,peak=0,first=0;
        for(int i=0;i<hz/5;++i,t+=dt) {
            tracker.update(t,Vec3(3,0,0),Vec3(3,0,0));
            const double estimate=tracker.latestEstimatedOmega().y();
            if(i==0) first=estimate;
            if(t50<0 && estimate>=1.5) t50=(i+1)*dt;
            if(t90<0 && estimate>=2.7) t90=(i+1)*dt;
            peak=std::max(peak,estimate);
        }
        check(first>0 && first<2.7,"velocity estimate uses KF rather than raw step at "+std::to_string(hz)+" Hz",first);
        check(t50>0 && t50<=0.012,"rate KF step t50 milliseconds at "+std::to_string(hz)+" Hz",t50*1000);
        check(t90>0 && t90<=0.025,"rate KF step t90 milliseconds at "+std::to_string(hz)+" Hz",t90*1000);
        check(peak<=3.21,"rate KF step peak rad/s at "+std::to_string(hz)+" Hz",peak);
        double stop10=-1,trough=0;
        for(int i=0;i<hz/5;++i,t+=dt) {
            tracker.update(t,Vec3(3,0,0),Vec3::Zero());
            const double estimate=tracker.latestEstimatedOmega().y();
            if(stop10<0 && estimate<=0.3) stop10=(i+1)*dt;
            trough=std::min(trough,estimate);
        }
        check(stop10>0 && stop10<=0.025,"rate KF stop to ten percent milliseconds at "+std::to_string(hz)+" Hz",stop10*1000);
        check(trough>=-0.21,"rate KF stop undershoot rad/s at "+std::to_string(hz)+" Hz",trough);
        check(tracker.latestEstimatedOmega().norm()<0.0001,
              "rate KF settles after stopping at "+std::to_string(hz)+" Hz",tracker.latestEstimatedOmega().norm());
        // Neither a transport discontinuity nor a new clock epoch may retain
        // rate/acceleration state from a previous moving segment.
        tracker.update(t+0.5,Vec3(3,0,0),Vec3(0.4,0,0));
        check((tracker.latestEstimatedOmega()-Vec3(0,0.4,0)).norm()<1e-12,
              "serial outage starts a fresh rate estimate at "+std::to_string(hz)+" Hz");
        tracker.resetHistory();
        check(tracker.latestEstimatedOmega().norm()==0,
              "clock reset exposes no stale rate estimate at "+std::to_string(hz)+" Hz");
        tracker.update(1,stationary_accel_imu,Vec3(0.7,0,0));
        const double restartError=(tracker.latestEstimatedOmega()-(Vec3(0,0.7,0)-tracker.stats().bias)).norm();
        check(restartError<1e-12,
              "new clock epoch seeds KF with the first measurement and current bias at "+std::to_string(hz)+" Hz",
              restartError);
    }
    {
        PoseTracker tracker;
        struct EstimatedSample {double time; Vec3 rawEstimate;};
        std::vector<EstimatedSample> interval;
        bool calibratedInTest=false,available=false;
        double source=0,previousMagnitude=0;
        for(int i=0;i<=2200;++i) {
            const double t=690+i*0.001;
            tracker.update(t,stationary_accel_imu,Vec3(0.03,0,0));
            const auto stats=tracker.stats();
            if(i<1980) continue;
            if(i==1980) source=t;
            interval.push_back({t,tracker.latestEstimatedOmega()+stats.bias});
            const auto flow=tracker.relativeVelocityFlow(source,t+0.008,&available);
            if(stats.calibrated) {
                Quat expected=Quat::Identity();
                const auto exactIncrement=[](const Vec3& rate,double dt) {
                    return Quat(Eigen::AngleAxisd(rate.norm()*dt,
                        rate.norm()>0?rate.normalized():Vec3::UnitX()));
                };
                for(size_t j=1;j<interval.size();++j)
                    expected=(expected*exactIncrement(interval[j].rawEstimate-stats.bias,
                        interval[j].time-interval[j-1].time)).normalized();
                expected=(expected*exactIncrement(interval.back().rawEstimate-stats.bias,0.008)).normalized();
                check(previousMagnitude>0.0005,
                      "bias cache test contains a pre-calibration velocity error",previousMagnitude);
                check(available && Quat(flow).angularDistance(expected)<1e-9,
                      "new bias estimate rebases cached KF rate history and forecast",
                      Quat(flow).angularDistance(expected));
                check(std::abs(tracker.latestEstimatedOmega().y())<0.000001,
                      "known constant gyro offset is removed from KF rate output",
                      tracker.latestEstimatedOmega().y());
                calibratedInTest=true;
                break;
            }
            previousMagnitude=Quat(flow).angularDistance(Quat::Identity());
        }
        check(calibratedInTest,"rate-history bias regression reaches stationary calibration");
    }
    {
        PoseTracker tracker;
        tracker.update(700,stationary_accel_imu,Vec3::Zero());
        const auto first=tracker.poseAt(700).q;
        const Vec3 tiltedForce=Quat(Eigen::AngleAxisd(0.4,Vec3::UnitZ()))*Vec3(0,-1,0);
        tracker.update(700.002,imuToCamera(tiltedForce),Vec3::Zero());
        const double absoluteCorrection=first.angularDistance(tracker.poseAt(700.002).q);
        const auto flow=tracker.relativeVelocityFlow(700,700.002);
        const Vec3 bias=tracker.stats().bias;
        const auto expected=rotationVector(-bias*0.002);
        check(absoluteCorrection>0.05,"test exercises a substantial gravity attitude correction",absoluteCorrection);
        check(Quat(flow).angularDistance(expected)<1e-10 && Quat(flow).angularDistance(Quat::Identity())<0.001,
              "gravity attitude correction is excluded from display velocity flow",
              Quat(flow).angularDistance(Quat::Identity()));
        bool available=false;
        const auto attitude=tracker.relativeAttitude(700,700.002,&available);
        check(available && std::abs(Quat(attitude).angularDistance(Quat::Identity())-absoluteCorrection)<1e-12 &&
              Quat(attitude).angularDistance(Quat(flow))>0.05,
              "attitude mode includes EKF gravity correction and differs from velocity mode",
              Quat(attitude).angularDistance(Quat(flow)));
    }
    {
        PoseTracker tracker;
        double t=800;
        for(int i=0;i<1500;++i,t+=step) tracker.update(t,stationary_accel_imu,Vec3::Zero());
        // Deliberately unmodelled bias creates an accumulated absolute drift.
        // A fresh camera frame may see only bias error since its own exposure.
        for(int i=0;i<10000;++i,t+=step) tracker.update(t,Vec3(3,0,0),Vec3(0.03,0,0));
        const double last=t-step;
        const auto flow=tracker.relativeVelocityFlow(last-0.02,last);
        check(tracker.poseAt(last).q.angularDistance(Quat::Identity())>0.5,
              "test contains long-run absolute drift");
        check(Quat(flow).angularDistance(rotationVector(Vec3(0,0.0006,0)))<1e-9,
              "new source anchor retains only short-interval gyro bias error",
              Quat(flow).angularDistance(Quat::Identity()));
        bool available=true;
        tracker.relativeVelocityFlow(last-3,last,&available);
        check(!available,"velocity flow rejects missing old history");
        tracker.relativeVelocityFlow(last,last+0.1001,&available);
        check(!available,"velocity flow rejects prediction beyond 100 ms");
        tracker.relativeVelocityFlow(last,last-0.001,&available);
        check(!available,"velocity flow rejects reversed time interval");
        const auto invalid=tracker.relativeVelocityFlow(std::numeric_limits<double>::quiet_NaN(),last,&available);
        check(!available && invalid.allFinite(),"velocity flow safely rejects non-finite time");
        const auto future=tracker.relativeVelocityFlow(last+0.004,last+0.016,&available);
        check(available && Quat(future).angularDistance(rotationVector(Vec3(0,0.00036,0)))<1e-9,
              "future source anchor excludes already predicted source duration");
        tracker.update(last+0.5,Vec3(3,0,0),Vec3(1,0,0));
        tracker.relativeVelocityFlow(last,last+0.5,&available);
        check(!available,"serial outage discards relative flow anchor");
        const auto savedBias=tracker.stats().bias;
        tracker.resetHistory();
        tracker.relativeVelocityFlow(last+0.5,last+0.51,&available);
        check(!available && !tracker.stats().initialized,"MCU clock reset discards motion history");
        check(tracker.stats().calibrated && (tracker.stats().bias-savedBias).norm()==0,
              "MCU clock reset preserves known stationary bias");
        tracker.update(1,stationary_accel_imu,Vec3::Zero());
        tracker.update(1.002,stationary_accel_imu,Vec3::Zero());
        const auto restarted=tracker.relativeVelocityFlow(1,1.002,&available);
        check(available && (restarted-Eigen::Matrix3d::Identity()).norm()<1e-10,
              "new clock epoch restarts source-relative flow without old motion");
    }
    return failures ? 1 : 0;
}
