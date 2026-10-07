#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>

namespace demo {
constexpr double pi=3.14159265358979323846;
using Vec3=Eigen::Vector3d;
using Quat=Eigen::Quaterniond;
inline Eigen::Matrix3d skew(const Vec3& v) {
    Eigen::Matrix3d s; s << 0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0; return s;
}
inline Quat rotationVector(const Vec3& v) {
    double n=v.norm(); return n<1e-12 ? Quat::Identity() : Quat(Eigen::AngleAxisd(n,v/n));
}
// Integrate the spherical velocity field dr/dt = omega x r using implicit
// midpoint (Cayley). No angle, quaternion or absolute orientation is involved.
// This linear field has the same 3x3 operator for every ray, so its three basis
// vectors can be propagated once on the CPU and applied to pixels on the GPU.
// Midpoint preserves |r|: changing the sphere radius cannot change projection.
inline Eigen::Matrix3d sphericalVelocityStep(const Vec3& omega,double dt) {
    const double speed=omega.norm();
    if(dt<=0 || speed==0) return Eigen::Matrix3d::Identity();
    // Bound both the sample duration and tangent travel per step. In particular,
    // a long display forecast must not become one large midpoint approximation.
    const int pieces=std::max(1,int(std::ceil(std::max(dt/0.002,speed*dt/0.01))));
    const Vec3 h=omega*(0.5*dt/pieces);
    const Eigen::Matrix3d k=skew(h);
    const Eigen::Matrix3d increment=Eigen::Matrix3d::Identity()+
        (2.0/(1.0+h.squaredNorm()))*(k+k*k);
    Eigen::Matrix3d flow=Eigen::Matrix3d::Identity();
    for(int i=0;i<pieces;++i) flow=(flow*increment).eval();
    return flow;
}
inline Vec3 imuToCamera(const Vec3& v) { return {v.y(),v.x(),-v.z()}; }
struct Pose { double time=0; Quat q=Quat::Identity(); Vec3 omega=Vec3::Zero(),alpha=Vec3::Zero(); double sigma=0; };
struct TrackingStats { uint64_t samples=0; bool initialized=false,stationary=false,calibrated=false; double lastTime=0, sigma=0; Vec3 bias=Vec3::Zero(); };

// Multiplicative error-state EKF: camera-to-world quaternion + gyro bias.
// Right attitude error, six covariance states [dtheta, dbias]. Gravity is
// specific-force UP (world -Y), not physical gravitational acceleration.
class PoseTracker {
    mutable std::mutex mutex_;
    Quat q_=Quat::Identity();
    Vec3 bias_=Vec3::Zero(), omega_=Vec3::Zero(), alpha_=Vec3::Zero();
    Vec3 filteredOmega_=Vec3::Zero();
    // Independent rate estimator for velocity-mode display. Filter in raw
    // camera coordinates; subtract the current EKF bias when querying the flow.
    // Keeping this separate preserves the attitude mode's existing corrections.
    Vec3 estimatedRawOmega_=Vec3::Zero(),estimatedRawAlpha_=Vec3::Zero();
    Eigen::Matrix2d velocityRateP_[3];
    Eigen::Matrix<double,6,6> p_=Eigen::Matrix<double,6,6>::Identity()*0.01;
    Eigen::Matrix<double,2,2> rateP_[3];
    double time_=0,stillSince_=0;
    Vec3 stillSum_=Vec3::Zero(),stillSum2_=Vec3::Zero(); int stillCount_=0;
    TrackingStats stats_;
    std::deque<Pose> history_;
    // Rates stay in camera/body coordinates. The velocity display path integrates
    // only the source-frame interval and never reads the absolute EKF attitude.
    struct GyroSample { double time; Vec3 estimatedRaw; };
    std::deque<GyroSample> gyroHistory_;
    struct RelativeCache {
        bool valid=false;
        double source=0,end=0;
        Vec3 bias=Vec3::Zero();
        Eigen::Matrix3d flow=Eigen::Matrix3d::Identity();
    };
    mutable RelativeCache relativeCache_;
    void resetVelocityEstimate() {
        estimatedRawOmega_.setZero();estimatedRawAlpha_.setZero();
        for(auto& p:velocityRateP_)p=Eigen::Matrix2d::Identity();
    }
    void updateVelocityEstimate(const Vec3& raw,double dt) {
        if(dt<=0){resetVelocityEstimate();estimatedRawOmega_=raw;return;}
        Eigen::Matrix2d f;f<<1,dt,0,1;
        Eigen::Matrix2d process;process<<dt*dt*dt/3,dt*dt/2,dt*dt/2,dt;
        for(int i=0;i<3;++i){
            Eigen::Vector2d x(estimatedRawOmega_[i],estimatedRawAlpha_[i]);x=f*x;
            auto& p=velocityRateP_[i];p=f*p*f.transpose()+process*25;
            const Eigen::Vector2d k=p.col(0)/(p(0,0)+0.0004);
            x+=k*(raw[i]-x[0]);
            const Eigen::RowVector2d h(1,0);
            const Eigen::Matrix2d j=Eigen::Matrix2d::Identity()-k*h;
            p=j*p*j.transpose()+0.0004*k*k.transpose();
            estimatedRawOmega_[i]=x[0];estimatedRawAlpha_[i]=std::clamp(x[1],-30.0,30.0);
        }
    }
    // Caller holds mutex_. Keep a relative attitude query within one history
    // snapshot, including across transport clock resets and serial outages.
    Pose poseAtLocked(double t,bool* inHistory=nullptr) const {
        if(inHistory) *inHistory=false;
        if(!std::isfinite(t)) return {};
        if(history_.empty()) return {};
        if(t<=history_.front().time) {if(inHistory)*inHistory=t==history_.front().time;return history_.front();}
        if(t>=history_.back().time) {
            Pose p=history_.back(); double dt=std::clamp(t-p.time,0.0,0.1);
            // Short-horizon constant-rate prediction responds to the newest gyro
            // immediately. The smoothed acceleration may still point the wrong
            // way after a stop/reversal, so use it for uncertainty, not rotation.
            double at=std::min(dt,0.02);
            p.q=(p.q*rotationVector(p.omega*dt)).normalized();
            p.sigma+=dt*0.02+0.5*at*at*p.alpha.norm()*0.1;
            p.time+=dt; if(inHistory)*inHistory=t<=history_.back().time+0.1;return p;
        }
        auto it=std::lower_bound(history_.begin(),history_.end(),t,[](const Pose& p,double x){return p.time<x;});
        auto lo=it-1;double f=(t-lo->time)/(it->time-lo->time);
        if(inHistory)*inHistory=true;
        return {t,lo->q.slerp(f,it->q),lo->omega*(1-f)+it->omega*f,lo->alpha*(1-f)+it->alpha*f,std::max(lo->sigma,it->sigma)};
    }
public:
    PoseTracker() { for(auto& p:rateP_) p=Eigen::Matrix2d::Identity();resetVelocityEstimate(); }
    void update(double t,const Vec3& accelImuG,const Vec3& gyroImuRadians) {
        std::lock_guard<std::mutex> lock(mutex_);
        Vec3 a=imuToCamera(accelImuG), raw=imuToCamera(gyroImuRadians);
        if(!a.allFinite() || !raw.allFinite() || !std::isfinite(t)) return;
        if(stats_.initialized && t<=time_) return;
        double dt=t-time_;
        if(!stats_.initialized) {
            if(a.norm()<0.5 || a.norm()>1.5) return;
            q_=Quat::FromTwoVectors(a.normalized(),Vec3(0,-1,0));
            stats_.initialized=true; dt=0;
        }
        // A serial outage must never integrate a stale rate across the whole gap.
        if(dt>0.1) {
            dt=0; history_.clear(); gyroHistory_.clear(); relativeCache_={};
            stillCount_=0; p_+=Eigen::Matrix<double,6,6>::Identity()*0.01;
        }
        Vec3 w=raw-bias_;
        if(dt>0) {
            q_=(q_*rotationVector(w*dt)).normalized();
            Eigen::Matrix<double,6,6> f=Eigen::Matrix<double,6,6>::Identity();
            f.block<3,3>(0,0)-=skew(w)*dt; f.block<3,3>(0,3)=-Eigen::Matrix3d::Identity()*dt;
            p_=f*p_*f.transpose();
            p_.diagonal().head<3>().array()+=2e-5*dt;
            p_.diagonal().tail<3>().array()+=1e-8*dt;
            // Existing auxiliary estimate for lever-arm correction and crop
            // margins. Attitude-mode prediction still uses the newest raw-bias
            // rate; velocity mode has its own explicitly filtered display rate.
            Eigen::Matrix2d f2; f2 << 1,dt,0,1;
            Eigen::Matrix2d process; process << dt*dt*dt/3,dt*dt/2,dt*dt/2,dt;
            for(int i=0;i<3;i++) {
                Eigen::Vector2d x(filteredOmega_[i],alpha_[i]); x=f2*x;
                auto& pp=rateP_[i]; pp=f2*pp*f2.transpose()+process*25;
                Eigen::Vector2d k=pp.col(0)/(pp(0,0)+0.0004);
                x+=k*(w[i]-x[0]); Eigen::RowVector2d h(1,0);
                Eigen::Matrix2d j=Eigen::Matrix2d::Identity()-k*h;
                pp=j*pp*j.transpose()+0.0004*k*k.transpose();
                filteredOmega_[i]=x[0]; alpha_[i]=std::clamp(x[1],-30.0,30.0);
            }
        } else { filteredOmega_=w; alpha_.setZero(); }
        // Known lever arm, metres, from camera centre to accelerometer.
        const Vec3 r(0,0.022,-0.015);
        a-=(alpha_.cross(r)+w.cross(w.cross(r)))/9.80665;
        double norm=a.norm();
        // Accelerometer correction is gated in translation/high acceleration.
        if(norm>0.92 && norm<1.08 && alpha_.norm()<8 && w.norm()<3) {
            Vec3 h=q_.conjugate()*Vec3(0,-1,0);
            Eigen::Matrix<double,3,6> H=Eigen::Matrix<double,3,6>::Zero(); H.block<3,3>(0,0)=skew(h);
            double noise=0.003+std::abs(norm-1)*0.5;
            Eigen::Matrix3d R=Eigen::Matrix3d::Identity()*noise;
            Eigen::Matrix3d s=H*p_*H.transpose()+R;
            Eigen::Matrix<double,6,3> k=p_*H.transpose()*s.ldlt().solve(Eigen::Matrix3d::Identity());
            Eigen::Matrix<double,6,1> dx=k*(a/norm-h);
            q_=(q_*rotationVector(dx.head<3>())).normalized(); bias_+=dx.tail<3>();
            auto j=(Eigen::Matrix<double,6,6>::Identity()-k*H).eval(); p_=j*p_*j.transpose()+k*R*k.transpose();
            Eigen::Matrix<double,6,6> reset=Eigen::Matrix<double,6,6>::Identity();
            reset.block<3,3>(0,0)-=0.5*skew(dx.head<3>()); p_=reset*p_*reset.transpose();
        }
        bool still=raw.norm()<0.12 && std::abs(norm-1)<0.15;
        if(still && !stats_.calibrated) {
            if(stillCount_==0) {stillSince_=t;stillSum_.setZero();stillSum2_.setZero();}
            stillSum_+=raw;stillSum2_+=raw.cwiseProduct(raw); ++stillCount_;
            if(t-stillSince_>=2.0 && stillCount_>=200) {
                Vec3 mean=stillSum_/stillCount_;
                Vec3 variance=stillSum2_/stillCount_-mean.cwiseProduct(mean);
                // User must hold still at startup / after explicit B. A six-axis
                // IMU cannot tell constant slow yaw from gyro bias; NEVER keep
                // applying zero-rate pseudo measurements during normal motion.
                if(variance.maxCoeff()<0.0001) {
                    bias_=mean; filteredOmega_=raw-bias_;alpha_.setZero();stats_.calibrated=true;
                    p_.bottomRightCorner<3,3>()=Eigen::Matrix3d::Identity()*1e-6;
                    p_.topRightCorner<3,3>().setZero();p_.bottomLeftCorner<3,3>().setZero();
                }
                stillSince_=t;stillSum_.setZero();stillSum2_.setZero();stillCount_=0;
            }
        } else {stillCount_=0;stillSum_.setZero();}
        // Use the latest sample and the final bias estimate from this update.
        omega_=raw-bias_;
        time_=t; stats_.samples++; stats_.stationary=still;
        stats_.lastTime=t;stats_.bias=bias_;stats_.sigma=std::sqrt(std::max(0.0,p_.topLeftCorner<3,3>().trace()/3));
        updateVelocityEstimate(raw,dt);
        history_.push_back({t,q_,omega_,alpha_,stats_.sigma});
        while(history_.size()>2 && history_.front().time<t-2) history_.pop_front();
        gyroHistory_.push_back({t,estimatedRawOmega_});
        while(gyroHistory_.size()>2 && gyroHistory_.front().time<t-2) gyroHistory_.pop_front();
    }
    // ROI margins need the newest rate/acceleration and sample time, without
    // forecasting absolute attitude. The velocity display path does not use q.
    Pose latestSample() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return history_.empty()?Pose{}:history_.back();
    }
    // Posterior rate at the latest IMU timestamp, not a future forecast. Mode 1
    // uses this estimate for its future segment; mode 2 keeps Pose::omega.
    Vec3 latestEstimatedOmega() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if(gyroHistory_.empty())return Vec3::Zero();
        return estimatedRawOmega_-bias_;
    }
    Pose poseAt(double t,bool* inHistory=nullptr) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return poseAtLocked(t,inHistory);
    }
    // Restores the EKF attitude path: each quaternion maps camera to world, so
    // q_source^-1 * q_target maps a target ray back into the source image.
    // Unlike velocity flow, attitude corrections inside this interval remain.
    Eigen::Matrix3d relativeAttitude(double sourceTime,double targetTime,bool* available=nullptr) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if(available) *available=false;
        if(!std::isfinite(sourceTime) || !std::isfinite(targetTime) || sourceTime>targetTime)
            return Eigen::Matrix3d::Identity();
        bool sourceValid=false,targetValid=false;
        const auto source=poseAtLocked(sourceTime,&sourceValid);
        const auto target=poseAtLocked(targetTime,&targetValid);
        if(!sourceValid || !targetValid) return Eigen::Matrix3d::Identity();
        if(available) *available=true;
        return (source.q.conjugate()*target.q).normalized().toRotationMatrix();
    }
    // Maps a ray in the target camera into the source camera: R_source<-target.
    // Estimated rates must be integrated over time; omega alone cannot describe a
    // turn followed by a stop. Each source image gets its own identity anchor,
    // so drift and gravity attitude corrections before its exposure cancel by
    // construction. Only gyro bias error over this short interval remains.
    Eigen::Matrix3d relativeVelocityFlow(double sourceTime,double targetTime,bool* available=nullptr) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if(available) *available=false;
        if(!std::isfinite(sourceTime) || !std::isfinite(targetTime) ||
           sourceTime>targetTime || gyroHistory_.empty() ||
           sourceTime<gyroHistory_.front().time || targetTime>gyroHistory_.back().time+0.1)
            return Eigen::Matrix3d::Identity();

        const double last=gyroHistory_.back().time;
        const double measuredEnd=std::max(sourceTime,std::min(targetTime,last));
        // Use one current bias estimate for the entire interval. A bias update
        // invalidates the prefix; it cannot inject a step in absolute attitude.
        auto& cache=relativeCache_;
        if(!cache.valid || cache.source!=sourceTime || cache.end>measuredEnd ||
           (cache.bias-bias_).squaredNorm()!=0) {
            cache={true,sourceTime,sourceTime,bias_,Eigen::Matrix3d::Identity()};
        }
        auto it=std::upper_bound(gyroHistory_.begin(),gyroHistory_.end(),cache.end,
            [](double x,const GyroSample& p){return x<p.time;});
        // Each posterior rate represents the interval ending at its IMU
        // timestamp. Keep true timestamps: filtering response is not a clock
        // offset. Fractional queries use only the intersecting interval.
        while(cache.end<measuredEnd && it!=gyroHistory_.end()) {
            const double end=std::min(measuredEnd,it->time);
            cache.flow=(cache.flow*sphericalVelocityStep(it->estimatedRaw-bias_,end-cache.end)).eval();
            cache.end=end; ++it;
        }
        Eigen::Matrix3d result=cache.flow;
        // Prediction is never cached: arrival of a real sample immediately
        // replaces it. Use the latest Kalman rate estimate without adding an
        // angular-acceleration forecast or silently switching back to raw gyro.
        const double ahead=targetTime-std::max(sourceTime,last);
        if(ahead>0) result=(result*sphericalVelocityStep(gyroHistory_.back().estimatedRaw-bias_,ahead)).eval();
        if(available) *available=true;
        return result;
    }
    // Called when the transport reports a new MCU clock epoch. Keep an already
    // measured stationary bias, but never join motion across the reset.
    void resetHistory() {
        std::lock_guard<std::mutex> lock(mutex_);
        history_.clear(); gyroHistory_.clear(); relativeCache_={};
        stats_.initialized=false; stats_.lastTime=0; time_=0;
        stillCount_=0; stillSum_.setZero(); stillSum2_.setZero();
        omega_.setZero(); filteredOmega_.setZero(); alpha_.setZero();
        resetVelocityEstimate();
    }
    TrackingStats stats() const {std::lock_guard<std::mutex> lock(mutex_);return stats_;}
    double relativeSigma(double horizon) const {
        std::lock_guard<std::mutex> lock(mutex_);
        double h=std::clamp(horizon,0.0,0.5);
        // Common absolute yaw uncertainty cancels in q_source^-1*q_target.
        // Bound only uncertainty accumulated over this short relative interval.
        double biasVariance=p_.bottomRightCorner<3,3>().diagonal().maxCoeff();
        return std::sqrt(std::max(0.0,2e-5*h+biasVariance*h*h));
    }
    void resetBiasCalibration(){std::lock_guard<std::mutex> lock(mutex_);stats_.calibrated=false;stillCount_=0;stillSum_.setZero();stillSum2_.setZero();}
};
}
