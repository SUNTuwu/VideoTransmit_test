#include "imu.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
using demo::ImuClockSync;
static void require(bool pass,const char* what){if(!pass)throw std::runtime_error(what);}
static bool observation(ImuClockSync& clock,double device,double offset,double out,double in){
    return clock.observe(device+offset-out,device,device+0.00002,device+0.00002+offset+in);
}
int main(){try{
    ImuClockSync clock;
    require(observation(clock,1,10,0.0002,0.015),"first startup reply");
    require(!clock.ready(),"do not publish one slow startup anchor");
    require(observation(clock,1.1,10,0.0002,0.0002),"second reply");
    require(observation(clock,1.2,10,0.0002,0.0002),"third reply");
    require(clock.ready()&&std::abs(clock.offset()-10)<1e-9,"minimum-delay warmup anchor");
    double before=clock.offset();
    require(!observation(clock,1.3,10,0.0002,0.015),"reject queued USB reply");
    require(clock.offset()==before,"queued reply cannot move established clock");
    require(observation(clock,1.4,10.002,0.0002,0.0002),"bounded clock correction");
    require(std::abs(clock.offset()-10.00025)<1e-9,"correction is limited to 250 us");
    require(clock.uncertainty()>0.0019,"report un-applied correction as uncertainty");
    require(observation(clock,13,10.002,0.004,0.004),"minimum RTT ages out after 10 seconds");
    require(clock.ready(),"expired RTT window does not reset ready state");
    require(!clock.observe(1,1,0.9,2),"reject backwards device timestamps");
    require(!clock.observe(2,1,1,1),"reject backwards host timestamps");
    require(!clock.observe(0,1,1.02,0.01),"reject implausible MCU turnaround");
    require(!clock.observe(0,1,1,std::numeric_limits<double>::infinity()),"reject nonfinite timestamps");
    clock.reset();require(!clock.ready(),"reset clears clock epoch");
    require(observation(clock,0.1,100,0.0002,0.0002),"clock restart epoch");
    require(std::abs(clock.offset()-100)<1e-9,"restart reanchors immediately during warmup");
    std::cout<<"PASS: startup warmup, delayed replies, bounded slew, rolling RTT, uncertainty, reset\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
