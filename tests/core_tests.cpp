#include "imu.hpp"
#include "roi.hpp"
#include <iostream>
#include <stdexcept>
using namespace demo;
void check(bool x,const char* s){if(!x)throw std::runtime_error(s);}
int main(){try{
    const char* s="123456789";check(crc32(reinterpret_cast<const uint8_t*>(s),9)==0xcbf43926u,"CRC32 reference vector");
    Eigen::Matrix3d m; m<<0,1,0,1,0,0,0,0,-1;check(std::abs(m.determinant()-1)<1e-12,"Extrinsic must be proper rotation");check((imuToCamera({1,2,3})-Vec3(2,1,-3)).norm()<1e-12,"IMU extrinsic axes");
    PoseTracker tracker;double t=10;for(int i=0;i<1000;i++){tracker.update(t,Vec3(-1,0,0),Vec3::Zero());t+=.002;}auto p0=tracker.poseAt(t);check(p0.q.angularDistance(Quat::Identity())<0.01,"Stationary alignment");
    // Rotate +Y(camera) at one radian/s. IMU +X maps to camera +Y.
    for(int i=0;i<500;i++){tracker.update(t,Vec3(-1,0,0),Vec3(1,0,0));t+=.002;}
    auto p1=tracker.poseAt(t);check(p1.q.angularDistance(Quat(Eigen::AngleAxisd(1,Vec3::UnitY())))<.03,"Integrated yaw direction and magnitude");
    auto pp=tracker.poseAt(t+.02);check((p1.q.conjugate()*pp.q).angularDistance(Quat(Eigen::AngleAxisd(.02,Vec3::UnitY())))<.01,"Forward prediction direction");
    bool in=false;tracker.poseAt(t-0.5,&in);check(in,"Historical interpolation");tracker.poseAt(t-10,&in);check(!in,"Reject unavailable history");
    Lens l;l.fx=l.fy=640*.5/l.thetaMax;l.cx=319.5;l.cy=239.5;auto rect=sourceRoi(640,480,l,Eigen::Matrix3d::Identity(),90,.75,.03);check(rect.w*rect.h<640*480,"Static ROI saves bandwidth");
    for(int i=0;i<20;i++){Eigen::Matrix3d rot=Eigen::AngleAxisd((i-10)*.025,Vec3(1,1,0).normalized()).toRotationMatrix();auto r=sourceRoi(640,480,l,rot,90,.75,.06);for(int y=0;y<83;y++)for(int x=0;x<101;x++){auto p=project(rot*Vec3(2.0*x/100-1,(2.0*y/82-1)*.75,1),l);if(p.x()>=0&&p.x()<640&&p.y()>=0&&p.y()<480)check(p.x()>=r.x&&p.x()<r.x+r.w&&p.y()>=r.y&&p.y()<r.y+r.h,"ROI must contain dense projected rays");}}
    std::cout<<"PASS protocol CRC, proper extrinsic, stationary EKF, yaw integration, prediction, history, conservative ROI\n";return 0;
}catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
