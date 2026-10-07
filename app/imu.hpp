#pragma once
#include "tracking.hpp"
#include <atomic>
#include <deque>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace demo {
inline uint32_t crc32(const uint8_t* data,size_t n) {uint32_t c=~0u;for(size_t i=0;i<n;i++){c^=data[i];for(int b=0;b<8;b++)c=(c>>1)^(0xedb88320u&-(c&1));}return ~c;}
inline uint64_t little(const uint8_t* p,int n) {uint64_t v=0;for(int i=0;i<n;i++)v|=uint64_t(p[i])<<(8*i);return v;}
// NTP-style midpoint estimates cannot resolve asymmetric USB delays. Keep the
// uncertainty and negative estimated ages visible instead of changing each
// sample's timestamp to its host receipt time (which would corrupt gyro dt).
class ImuClockSync {
    struct Observation {double time,rtt;};
    std::deque<Observation> observations_;
    double offset_=0,bestRtt_=0,uncertainty_=0;
    bool ready_=false;
public:
    void reset(){observations_.clear();offset_=bestRtt_=uncertainty_=0;ready_=false;}
    bool observe(double t0,double t1,double t2,double t3){
        double rtt=(t3-t0)-(t2-t1);
        if(!std::isfinite(rtt)||!std::isfinite(t0+t1+t2+t3)||t2<t1||t3<t0||
           t2-t1>0.01||rtt<0||rtt>0.05)return false;
        while(!observations_.empty()&&t3-observations_.front().time>10)observations_.pop_front();
        observations_.push_back({t3,rtt});bestRtt_=rtt;
        for(const auto& o:observations_)bestRtt_=std::min(bestRtt_,o.rtt);
        if(rtt>std::max(bestRtt_*1.5,0.002))return false;
        double estimate=((t0-t1)+(t3-t2))*0.5;
        offset_=ready_?offset_+std::clamp(estimate-offset_,-0.00025,0.00025):estimate;
        uncertainty_=rtt*0.5+std::abs(estimate-offset_);
        // Warm up for three round trips before publishing clock-mapped gyro
        // samples. One delayed startup reply must not anchor several seconds
        // of negative age while the normal bounded correction catches up.
        ready_=ready_||observations_.size()>=3;return true;
    }
    bool ready()const{return ready_;}
    double offset()const{return offset_;}
    double bestRtt()const{return bestRtt_;}
    double uncertainty()const{return uncertainty_;}
};
struct ImuStats {
    uint64_t packets=0,crcErrors=0,missing=0,syncReplies=0,syncRejected=0;
    uint64_t hostReadBatches=0,hostReadBytes=0,futureSamples=0,nonmonotonicSamples=0;
    uint64_t overrunPackets=0,polledPackets=0;
    uint16_t deviceDrops=0,flags=0;
    uint32_t receiveBatchPackets=0;
    double syncRttMs=0,syncBestRttMs=0,syncUncertaintyMs=0,offset=0;
    double lastReceiptTime=0,lastSampleTime=0,transportAgeMs=0,receiveGapMs=0;
    bool synced=false,connected=false;std::string error;
};
class ImuReader {
    PoseTracker& tracker_;
    std::atomic<bool> running_{false}; std::thread thread_;
    mutable std::mutex mutex_; ImuStats stats_;
    std::string port_,log_;
    void run();
public:
    explicit ImuReader(PoseTracker& t):tracker_(t){}
    ~ImuReader(){stop();}
    void start(const std::string& port,const std::string& log=""){port_=port;log_=log;running_=true;thread_=std::thread(&ImuReader::run,this);}
    void stop(){running_=false;if(thread_.joinable())thread_.join();}
    ImuStats stats()const{std::lock_guard<std::mutex> l(mutex_);return stats_;}
};
}
