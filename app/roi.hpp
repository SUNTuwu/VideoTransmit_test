#pragma once
#include "tracking.hpp"
#include <array>
#include <limits>
namespace demo {
struct Lens { double fx=0,fy=0,cx=0,cy=0,thetaMax=105*pi/180;std::array<double,4> k{0,0,0,0};double validRadius=0; };
struct Rect {int x=0,y=0,w=0,h=0;};
inline Eigen::Vector2d project(const Vec3& v,const Lens& l){double r=std::hypot(v.x(),v.y()),t=std::atan2(r,v.z()),t2=t*t;double d=t*(1+t2*(l.k[0]+t2*(l.k[1]+t2*(l.k[2]+t2*l.k[3]))));return {l.cx+l.fx*v.x()*d/std::max(r,1e-12),l.cy+l.fy*v.y()*d/std::max(r,1e-12)};}
// Enclose a grid of pinhole rays plus a conservative spherical interpolation
// bound. Distortion derivative/radial magnification bounds cover all theta in
// the usable lens. Dynamic angular padding protects the next camera interval.
inline Rect sourceRoi(int w,int h,const Lens& l,const Eigen::Matrix3d& rotation,double fov,double aspect,double angularPadding){
    if(angularPadding>0.45 || l.thetaMax>=3.0)return {0,0,w,h};
    constexpr int nx=20,ny=16;double tanx=std::tan(fov*pi/360),tany=tanx*aspect;
    double minx=1e20,miny=1e20,maxx=-1e20,maxy=-1e20;
    double meshAngle=std::hypot(tanx/nx,tany/ny);
    for(int y=0;y<=ny;y++)for(int x=0;x<=nx;x++){
        Vec3 ray=rotation*Vec3((2.0*x/nx-1)*tanx,(2.0*y/ny-1)*tany,1);
        double t=std::atan2(std::hypot(ray.x(),ray.y()),ray.z());
        // Crossing the projection singularity / valid lens edge is handled by
        // retaining the source; shader enforces the exact valid field of view.
        if(t+meshAngle+angularPadding>=l.thetaMax)return {0,0,w,h};
        auto p=project(ray,l);minx=std::min(minx,p.x());miny=std::min(miny,p.y());maxx=std::max(maxx,p.x());maxy=std::max(maxy,p.y());
    }
    double derivative=1,radial=1;for(int i=0;i<4;i++){double term=std::abs(l.k[i])*std::pow(l.thetaMax,2*i+2);derivative+=(2*i+3)*term;radial+=term;}
    double bound=std::max(derivative,radial*l.thetaMax/std::sin(l.thetaMax))*std::max(l.fx,l.fy);
    double pad=std::ceil(bound*(meshAngle+angularPadding))+3;
    int x=std::clamp(int(std::floor(minx-pad)),0,w-1),y=std::clamp(int(std::floor(miny-pad)),0,h-1);
    int right=std::clamp(int(std::ceil(maxx+pad))+1,x+1,w),bottom=std::clamp(int(std::ceil(maxy+pad))+1,y+1,h);
    // Quantization reduces allocation/copy geometry churn.
    x=(x/16)*16;y=(y/16)*16;right=std::min(w,((right+15)/16)*16);bottom=std::min(h,((bottom+15)/16)*16);
    return {x,y,right-x,bottom-y};
}
inline bool contains(const Rect& a,const Rect& b){return a.x<=b.x&&a.y<=b.y&&a.x+a.w>=b.x+b.w&&a.y+a.h>=b.y+b.h;}
}
