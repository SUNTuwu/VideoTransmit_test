#include "capture.hpp"
#include "imu.hpp"
#include "renderer.hpp"
#include "roi.hpp"
#include "pacing.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <thread>
#include <cstring>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#endif
using namespace demo;
namespace fs=std::filesystem;
enum class WarpMode { Velocity=1, Attitude=2 };
static const char* warpModeName(WarpMode mode){return mode==WarpMode::Velocity?"VELOCITY":"ATTITUDE";}
static WarpMode parseWarpMode(const std::string& name){
    if(name=="velocity")return WarpMode::Velocity;
    if(name=="attitude")return WarpMode::Attitude;
    throw std::runtime_error("--warp-mode must be velocity or attitude");
}
struct Options {
    std::string port="COM3",config="config/default.cfg",record,screenshot,metrics="artifacts/runtime.csv";
    int width=640,height=480,sourceWidth=640,sourceHeight=480,device=-1;
    double seconds=0,hz=60,fov=90,latency=35,prediction=30,sourceFps=60,maxFrameAgeMs=500,brightness=5;
    bool synthetic=false,noImu=false,validation=false,roi=true,list=false,calibrated=false,immediate=false,rawPreview=true,uncapped=false;
    WarpMode warpMode=WarpMode::Attitude;
    std::map<std::string,double> cfg;
};
struct RepeatKey {
    bool down=false;
    double next=0;
    bool fire(bool pressed,double now) {
        if(!pressed){down=false;return false;}
        if(!down){down=true;next=now+0.35;return true;}
        if(now>=next){next=now+0.10;return true;}
        return false;
    }
};
static void loadConfig(Options& o,const std::string& file){std::ifstream f(file);if(!f)throw std::runtime_error("Cannot read config: "+file);std::string line;while(std::getline(f,line)){auto c=line.find('#');if(c!=std::string::npos)line.resize(c);auto eq=line.find('=');if(eq==std::string::npos)continue;auto key=line.substr(0,eq);key.erase(std::remove_if(key.begin(),key.end(),[](unsigned char c){return std::isspace(c);}),key.end());o.cfg[key]=std::stod(line.substr(eq+1));}auto get=[&](std::string k,double v){return o.cfg.count(k)?o.cfg[k]:v;};o.hz=get("display_hz",o.hz);o.fov=get("fov_deg",o.fov);o.latency=get("camera_latency_ms",o.latency);o.prediction=get("display_prediction_ms",o.prediction);o.brightness=get("brightness_gain",o.brightness);o.calibrated=get("latency_calibrated",0)>0;o.sourceWidth=int(get("source_width",o.sourceWidth));o.sourceHeight=int(get("source_height",o.sourceHeight));o.width=int(get("output_width",o.width));o.height=int(get("output_height",o.height));o.sourceFps=get("source_fps",o.sourceFps);o.maxFrameAgeMs=get("max_frame_age_ms",o.maxFrameAgeMs);}
static Options args(int argc,char** argv){Options o;if(fs::exists(o.config))loadConfig(o,o.config);for(int i=1;i<argc;i++){std::string a=argv[i];auto val=[&](){if(i+1>=argc)throw std::runtime_error("Missing value for "+a);return std::string(argv[++i]);};if(a=="--help"){std::cout<<"imu_fisheye [--synthetic] [--no-imu] [--port COM3] [--seconds N]\n --list-cameras --device INDEX --config FILE --width 640 --height 480\n --source-width 640 --source-height 480 --source-fps 60 --display-hz 60 --fov 90\n --camera-latency-ms 35 --prediction-ms 30 --max-frame-age-ms 500 --no-roi --validation\n --screenshot artifacts/view.ppm --metrics artifacts/runtime.csv --brightness 5\n --raw-preview (default) / --no-raw-preview; --uncapped / --paced\n --warp-mode attitude (default) / velocity\n --record-sync artifacts/sync --seconds 20 (standalone calibration recorder)\n Keys: UP/DOWN brightness +/-0.25; LEFT/RIGHT camera delay +/-5ms\n SHIFT+LEFT/RIGHT display prediction +/-5ms; +/- camera gain\n SPACE compensation; R ROI; B recalibrate bias; V raw camera window; T cycle 60/120/180 Hz submissions; U toggle uncapped; 1 velocity / 2 attitude; ESC close focused view\n";std::exit(0);}else if(a=="--warp-mode")o.warpMode=parseWarpMode(val());else if(a=="--port")o.port=val();else if(a=="--config"){o.config=val();loadConfig(o,o.config);}else if(a=="--width")o.width=std::stoi(val());else if(a=="--height")o.height=std::stoi(val());else if(a=="--source-width")o.sourceWidth=std::stoi(val());else if(a=="--source-height")o.sourceHeight=std::stoi(val());else if(a=="--source-fps")o.sourceFps=std::stod(val());else if(a=="--max-frame-age-ms")o.maxFrameAgeMs=std::stod(val());else if(a=="--device")o.device=std::stoi(val());else if(a=="--display-hz"||a=="--render-hz")o.hz=std::stod(val());else if(a=="--seconds")o.seconds=std::stod(val());else if(a=="--fov")o.fov=std::stod(val());else if(a=="--camera-latency-ms")o.latency=std::stod(val());else if(a=="--prediction-ms")o.prediction=std::stod(val());else if(a=="--brightness")o.brightness=std::stod(val());else if(a=="--screenshot")o.screenshot=val();else if(a=="--metrics")o.metrics=val();else if(a=="--record-sync")o.record=val();else if(a=="--synthetic")o.synthetic=true;else if(a=="--no-imu")o.noImu=true;else if(a=="--raw-preview")o.rawPreview=true;else if(a=="--no-raw-preview")o.rawPreview=false;else if(a=="--no-roi")o.roi=false;else if(a=="--validation")o.validation=true;else if(a=="--uncapped")o.uncapped=true;else if(a=="--paced")o.uncapped=false;else if(a=="--immediate")o.immediate=true;else if(a=="--list-cameras")o.list=true;else throw std::runtime_error("Unknown option: "+a);}if(!std::isfinite(o.brightness)||o.brightness<0.25||o.brightness>16||!std::isfinite(o.hz)||o.hz<1||o.hz>500||o.fov<20||o.fov>160||o.latency<0||o.latency>500||o.prediction<0||o.prediction>100||o.width<64||o.height<64||o.sourceWidth<64||o.sourceHeight<64||!std::isfinite(o.sourceFps)||o.sourceFps<1||o.sourceFps>500||!std::isfinite(o.maxFrameAgeMs)||o.maxFrameAgeMs<1||o.maxFrameAgeMs>2000)throw std::runtime_error("Options outside supported range");return o;}
static Lens lensFor(const Options& o,int width,int height){Lens l;auto get=[&](const std::string& k,double d){auto it=o.cfg.find(k);return it==o.cfg.end()?d:it->second;};double sx=width/get("calibration_width",640),sy=height/get("calibration_height",480);l.thetaMax=get("theta_max_deg",105)*pi/180;l.fx=get("fx",0)*sx;l.fy=get("fy",0)*sy;l.cx=get("cx",0)*sx;l.cy=get("cy",0)*sy;if(l.fx<=0)l.fx=width*0.5/l.thetaMax;if(l.fy<=0)l.fy=l.fx;if(l.cx==0)l.cx=(width-1)*0.5;if(l.cy==0)l.cy=(height-1)*0.5;for(int i=0;i<4;i++)l.k[i]=get("k"+std::to_string(i+1),0);l.validRadius=get("valid_radius",0)*sx;return l;}
static std::shared_ptr<CameraFrame> syntheticFrame(int width,int height,uint64_t seq,double t){
    static std::shared_ptr<CameraFrame> base;
    if(!base||base->width!=width||base->height!=height){base=std::make_shared<CameraFrame>();base->width=width;base->height=height;base->rgba.resize(size_t(width)*height*4);for(int y=0;y<height;y++)for(int x=0;x<width;x++){size_t p=(size_t(y)*width+x)*4;bool ok=std::hypot(x-width/2.0,y-height/2.0)<width*0.5;bool grid=x%40<2||y%40<2;base->rgba[p]=ok?(grid?255:uint8_t(x*255/width)):0;base->rgba[p+1]=ok?(grid?255:uint8_t(y*255/height)):0;base->rgba[p+2]=ok?(grid?255:80):0;base->rgba[p+3]=255;}}
    auto f=std::make_shared<CameraFrame>(*base);f->sequence=seq;f->hostReceiptSeconds=t;return f;
}
static void parentDirectory(const std::string& path){auto p=fs::path(path).parent_path();if(!p.empty())fs::create_directories(p);}
static void uploadRoi(imu_demo::VulkanRenderer& renderer,const CameraFrame& f,const Rect& r){
    renderer.upload_roi(f.width,f.height,r.x,r.y,r.w,r.h,f.rgba.data(),size_t(f.width)*4,f.sequence,f.pixelFormat);
}
static int recordSync(const Options& o,CameraCapture& camera,ImuReader& imu){
    parentDirectory(o.record);std::ofstream frames(o.record+".frames",std::ios::binary);if(!frames)throw std::runtime_error("Cannot create calibration recording");
    uint32_t w=160,h=120;frames.write("FSEQ0001",8);frames.write(reinterpret_cast<char*>(&w),4);frames.write(reinterpret_cast<char*>(&h),4);
    std::vector<uint8_t> gray(w*h);double begin=cameraSteadySeconds(),lastPrint=0;uint64_t seq=0,count=0;
    std::cout<<"CALIBRATION: hold still 2 seconds, then rotate yaw/pitch sharply back and forth 5-8 times; avoid translation.\n";
    while(cameraSteadySeconds()-begin<(o.seconds>0?o.seconds:20)){
        auto f=camera.latest();if(f&&f->sequence!=seq){seq=f->sequence;for(uint32_t y=0;y<h;y++)for(uint32_t x=0;x<w;x++){auto p=f->rgba.data()+(size_t(y*f->height/h)*f->width+x*f->width/w)*4;const bool bgra=f->pixelFormat==imu_demo::PixelFormat::Bgra8;gray[y*w+x]=uint8_t((77*int(p[bgra?2:0])+150*int(p[1])+29*int(p[bgra?0:2]))>>8);}frames.write(reinterpret_cast<const char*>(&f->hostReceiptSeconds),8);frames.write(reinterpret_cast<const char*>(&seq),8);frames.write(reinterpret_cast<const char*>(gray.data()),gray.size());count++;}
        double elapsed=cameraSteadySeconds()-begin;if(elapsed-lastPrint>=1){auto s=imu.stats();std::cout<<"record "<<int(elapsed)<<"s frames="<<count<<" imu="<<s.packets<<" synced="<<s.synced<<'\n';lastPrint=elapsed;}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }std::cout<<"Saved "<<o.record<<".frames and .imu.csv; run tools/align_latency.py\n";return count>=30?0:2;
}
int main(int argc,char** argv){try{
    auto o=args(argc,argv);
    if(o.list){std::string error;for(auto& d:CameraCapture::listDevices(error)){std::cout<<d.index<<": "<<d.name<<" ["<<d.identifier<<"]\n";for(auto& f:d.formats)std::cout<<"  "<<f.width<<'x'<<f.height<<" "<<f.fps<<"fps "<<f.pixelFormat<<'\n';}if(!error.empty())std::cerr<<error<<'\n';return error.empty()?0:1;}
#ifdef _WIN32
    timeBeginPeriod(1);struct TimerEnd{~TimerEnd(){timeEndPeriod(1);}} timerEnd;
#endif
    PoseTracker tracker;ImuReader imu(tracker);CameraCapture camera;
    const double syntheticFps=std::min(o.sourceFps,30.0);
    double cameraInterval=1.0/syntheticFps;
    if(!o.synthetic){CameraOptions co;co.width=o.sourceWidth;co.height=o.sourceHeight;co.fps=o.sourceFps;co.deviceIndex=o.device;std::string error;if(!camera.start(co,error))throw std::runtime_error(error);auto f=camera.activeFormat();cameraInterval=1.0/std::max(f.fps,1.0);std::cout<<"Camera "<<f.width<<'x'<<f.height<<" @ "<<f.fps<<" "<<f.pixelFormat<<'\n';}
    if(!o.noImu&&!o.synthetic){if(!o.record.empty())parentDirectory(o.record);imu.start(o.port,o.record.empty()?"":o.record+".imu.csv");}
    if(!o.record.empty()){if(o.synthetic||o.noImu)throw std::runtime_error("Calibration requires real camera and IMU");return recordSync(o,camera,imu);}
    imu_demo::VulkanRenderer renderer;renderer.init(o.width,o.height,"IMU Fisheye Timewarp","",o.validation,o.immediate);
    std::unique_ptr<imu_demo::VulkanRenderer> raw;
    uint64_t rawUploadedSequence=0,rawDrawnSequence=0,rawDrawCount=0,lastRawDrawCount=0;
    double rawDrawnBrightness=-1;
    std::pair<int,int> rawDrawnSize{};
    auto openRaw=[&](){
        try {
            auto window=std::make_unique<imu_demo::VulkanRenderer>();
            const double scale=std::min(960.0/o.sourceWidth,720.0/o.sourceHeight);
            window->init(std::max(64,int(o.sourceWidth*scale)),std::max(64,int(o.sourceHeight*scale)),
                         "RAW CAMERA - no compensation / no dewarp","",o.validation,true);
            window->place_beside(renderer);
            raw=std::move(window);rawUploadedSequence=rawDrawnSequence=0;
            rawDrawnBrightness=-1;rawDrawnSize={};
        } catch(const std::exception& e) {
            std::cerr<<"Raw preview unavailable: "<<e.what()<<'\n';
        }
    };
    if(o.rawPreview)openRaw();
    auto initialFb=renderer.framebuffer_size();
    std::cout<<"GPU "<<renderer.stats().device_name<<" present="<<renderer.stats().present_mode<<" validation="<<renderer.stats().validation_enabled<<"\nOutput "<<initialFb.first<<'x'<<initialFb.second<<(o.uncapped?" UNCAPPED submissions (display refresh unchanged)":" paced rendering")<<"; target "<<o.hz<<" Hz\nCamera latency "<<o.latency<<" ms ("<<(o.calibrated?"calibrated":"UNMEASURED provisional")<<") prediction "<<o.prediction<<" ms; maximum retained frame age "<<o.maxFrameAgeMs<<" ms\n";
    std::cout<<"WARP MODE "<<int(o.warpMode)<<' '<<warpModeName(o.warpMode)<<" (1 velocity / 2 attitude)\n";
    parentDirectory(o.metrics);std::ofstream metrics(o.metrics);metrics<<"time,render_fps,camera_fps,gpu_ms,draw_ms,receipt_age_ms,estimated_image_age_ms,imu_age_ms,imu_rate,roi_fraction,synthetic_frames,crc_errors,sequence_gaps,sync_rtt_ms,compensation,validation_errors,source_width,source_height,output_width,output_height,brightness_gain,camera_latency_ms,prediction_ms,hardware_gain,hardware_gain_pending,raw_preview,raw_fps,raw_gpu_ms,raw_uploads,imu_transport_age_ms,imu_receive_gap_ms,imu_read_batch,sync_best_rtt_ms,sync_uncertainty_ms,imu_future_samples,imu_nonmonotonic_samples,upload_gpu_ms,cpu_frame_wait_ms,cpu_upload_wait_ms,cpu_upload_copy_ms,cpu_acquire_ms,cpu_present_ms,uploaded_bytes,cpu_flow_ms,pose_to_render_call_ms,uncapped,camera_sequence,camera_skipped_frames,camera_source_timestamp_valid,camera_source_timestamp_s,camera_host_receipt_s,camera_rgba_copy_ms,imu_overrun_packets,imu_polled_packets,imu_device_drops_low16,warp_mode,render_target_hz,pacer_wake_lateness_ms,pacer_skipped_deadlines,pose_to_submit_ms,submit_interval_ms,render_submissions,camera_publish_delay_ms,source_bgra\n";
    double start=cameraSteadySeconds(),lastStats=start;
    FrameSchedule schedule(start,o.hz);FrameDeadlineWaiter deadlineWaiter;
    std::cout<<"Render timer: "<<(deadlineWaiter.highResolution()?"high-resolution waitable":"portable wait")<<"; T cycles 60/120/180 Hz submissions\n";
    double wakeLatenessMs=0,poseToSubmitMs=0,submitIntervalMs=0,lastSubmitTime=0;uint64_t cameraCount=0,lastCameraCount=0,drawCount=0,lastDrawCount=0,synthCount=0,lastImuCount=imu.stats().packets;
    // Only gaps between frames observed by this consumer are counted. The
    // producer sequence also includes publications overwritten in the latest slot.
    uint64_t cameraSkippedFrames=0;
    std::shared_ptr<const CameraFrame> frame;Rect uploaded{};Lens lens;bool compensation=true,prevSpace=false,prevR=false,prevB=false,screenshotTaken=false;
    double lastAge=0,lastImuAge=0,roiFraction=1;
    RepeatKey brighter,darker,earlier,later,gainUp,gainDown;
    bool prevV=false,prevU=false,prevT=false,prevVelocity=false,prevAttitude=false;
    double flowCpuMs=0,poseToRenderCallMs=0;
    int desiredGain=camera.gainState().value;
    while(!renderer.should_close()){
        renderer.poll_events();if(renderer.key_pressed(256))break;
        if(raw&&(raw->should_close()||raw->key_pressed(256)))raw.reset();
        auto key=[&](int code){return renderer.key_pressed(code)||(raw&&raw->key_pressed(code));};
        const bool vkey=key(86);
        if(vkey&&!prevV){if(raw)raw.reset();else openRaw();}
        prevV=vkey;
        const bool ukey=key(85);
        if(ukey&&!prevU){o.uncapped=!o.uncapped;schedule.reset(cameraSteadySeconds(),o.hz);std::cout<<"RENDER "<<(o.uncapped?"UNCAPPED":"PACED")<<'\n';}
        prevU=ukey;
        const bool tkey=key(84);
        if(tkey&&!prevT){
            o.hz=o.hz<90?120:o.hz<150?180:60;o.uncapped=false;
            schedule.reset(cameraSteadySeconds(),o.hz);
            std::cout<<"RENDER SUBMIT TARGET "<<o.hz<<" Hz (screen refresh unchanged)\n";
        }
        prevT=tkey;
        const bool velocityKey=key(49)||key(321),attitudeKey=key(50)||key(322);
        WarpMode requestedMode=o.warpMode;
        if(velocityKey&&!prevVelocity)requestedMode=WarpMode::Velocity;
        if(attitudeKey&&!prevAttitude)requestedMode=WarpMode::Attitude;
        prevVelocity=velocityKey;prevAttitude=attitudeKey;
        if(requestedMode!=o.warpMode){
            o.warpMode=requestedMode;
            // Re-evaluate the current source ROI without clearing IMU history,
            // bias or clock calibration, so both paths can be compared live.
            uploaded={};
            std::cout<<"WARP MODE "<<int(o.warpMode)<<' '<<warpModeName(o.warpMode)<<'\n';
        }
        double t=cameraSteadySeconds();if(o.seconds>0&&t-start>=o.seconds)break;
        // Keys only change parameters. Camera USB control writes run on the
        // capture worker, so holding a key cannot block the display on its I/O.
        bool changed=false;
        if(brighter.fire(key(265),t)){o.brightness=std::min(16.0,o.brightness+0.25);changed=true;}
        if(darker.fire(key(264),t)){o.brightness=std::max(0.25,o.brightness-0.25);changed=true;}
        bool shift=key(340)||key(344);
        int delayStep=int(later.fire(key(262),t))-int(earlier.fire(key(263),t));
        if(delayStep){
            if(shift)o.prediction=std::clamp(o.prediction+delayStep*5.0,0.0,100.0);
            else{o.latency=std::clamp(o.latency+delayStep*5.0,0.0,500.0);o.calibrated=false;}
            changed=true;
        }
        auto gain=camera.gainState();
        if(!gain.pending)desiredGain=gain.value;
        int gainStep=int(gainUp.fire(key(61)||key(334),t))-
            int(gainDown.fire(key(45)||key(333),t));
        if(gainStep&&gain.supported){
            int requested=std::clamp(desiredGain+gainStep*gain.step,gain.minimum,gain.maximum);
            if(requested!=desiredGain){
                std::string error;
                if(camera.requestGain(requested,error))desiredGain=requested;
                else std::cerr<<"Gain request: "<<error<<'\n';
            }
        }
        if(changed)std::cout<<"CONTROL brightness="<<o.brightness<<" camera_delay_ms="<<o.latency<<" prediction_ms="<<o.prediction<<'\n';
        if(!o.uncapped){
            const double deadline=schedule.deadline();deadlineWaiter.wait(deadline);
            const double wake=cameraSteadySeconds();wakeLatenessMs=std::max(0.0,(wake-deadline)*1000);
            schedule.advance(wake);
        }
        bool space=key(32),rkey=key(82);if(space&&!prevSpace)compensation=!compensation;if(rkey&&!prevR)o.roi=!o.roi;prevSpace=space;prevR=rkey;
        bool bkey=key(66);if(bkey&&!prevB)tracker.resetBiasCalibration();prevB=bkey;
        t=cameraSteadySeconds();
        std::shared_ptr<const CameraFrame> fresh;
        if(o.synthetic){uint64_t simulated=uint64_t((t-start)*syntheticFps)+1;if(!frame||simulated!=frame->sequence){fresh=syntheticFrame(o.sourceWidth,o.sourceHeight,simulated,start+double(simulated-1)/syntheticFps);}}
        else fresh=camera.latest();
        bool newFrame=fresh&&(!frame||fresh->sequence!=frame->sequence);
        if(newFrame){
            if(frame&&fresh->sequence>frame->sequence)
                cameraSkippedFrames+=fresh->sequence-frame->sequence-1;
            if(frame&&fresh->sequence>frame->sequence&&fresh->hostReceiptSeconds>frame->hostReceiptSeconds){
                double measured=(fresh->hostReceiptSeconds-frame->hostReceiptSeconds)/double(fresh->sequence-frame->sequence);
                cameraInterval=0.8*cameraInterval+0.2*std::clamp(measured,0.002,1.0);
            }
            frame=fresh;lens=lensFor(o,frame->width,frame->height);cameraCount++;uploaded={};
        }
        if(!frame){if(t-start>8)throw std::runtime_error("No camera frames: "+camera.lastError());std::this_thread::sleep_for(std::chrono::milliseconds(1));continue;}
        bool historical=false,active=false;
        auto ts=tracker.stats();auto is=imu.stats();
        Pose target;
        Eigen::Matrix3d rot=Eigen::Matrix3d::Identity();
        auto refreshWarp=[&](){
            const double beginFlow=cameraSteadySeconds();
            t=beginFlow;ts=tracker.stats();is=imu.stats();target=tracker.latestSample();
            lastAge=(t-frame->hostReceiptSeconds)*1000;
            lastImuAge=ts.initialized?(t-ts.lastTime)*1000:1e9;
            const double sourceTime=frame->hostReceiptSeconds-o.latency*.001;
            const double targetTime=t+o.prediction*.001;
            // Both modes use the same source image time and display horizon.
            // Attitude restores the original historical/predicted pose path;
            // velocity integrates only this image's spherical velocity field.
            if(o.warpMode==WarpMode::Attitude)
                rot=tracker.relativeAttitude(sourceTime,targetTime,&historical);
            else
                rot=tracker.relativeVelocityFlow(sourceTime,targetTime,&historical);
            active=compensation&&historical&&ts.calibrated&&lastImuAge<50&&
                   lastAge<o.maxFrameAgeMs&&is.synced;
            if(!active)rot.setIdentity();
            if(o.synthetic&&compensation)rot=Eigen::AngleAxisd(0.18*std::sin((t-start)*1.4),Vec3::UnitY()).toRotationMatrix();
            flowCpuMs+=(cameraSteadySeconds()-beginFlow)*1000;
        };
        refreshWarp();
        auto fb=renderer.framebuffer_size();double aspect=fb.first?double(fb.second)/fb.first:double(o.height)/o.width;
        double relativeHorizon=std::max(0.0,t+(o.prediction+o.latency)*0.001-frame->hostReceiptSeconds);
        // Retain more border while a slower camera image is reused. This is a
        // crop margin, independent of the tracker's <=100 ms prediction limit.
        double cropLookahead=std::clamp(1.5*cameraInterval,std::min(1/o.hz,0.25),0.25);
        double protection=0.025+std::min(0.25,tracker.relativeSigma(relativeHorizon)*3)+target.omega.norm()*(cropLookahead+is.syncUncertaintyMs*.001)+target.alpha.norm()*0.5*cropLookahead*cropLookahead;
        Rect needed=o.roi?sourceRoi(frame->width,frame->height,lens,rot,o.fov,aspect,protection):Rect{0,0,frame->width,frame->height};
        // A source ROI only expands until the next real camera frame.
        auto retainRoi=[&](Rect request){
            int left=request.x,top=request.y,right=request.x+request.w,bottom=request.y+request.h;
            if(uploaded.w>0){left=std::min(left,uploaded.x);top=std::min(top,uploaded.y);right=std::max(right,uploaded.x+uploaded.w);bottom=std::max(bottom,uploaded.y+uploaded.h);}
            const int guard=o.roi?32:0;
            left=std::max(0,left-guard);top=std::max(0,top-guard);right=std::min(frame->width,right+guard);bottom=std::min(frame->height,bottom+guard);
            uploaded={left,top,right-left,bottom-top};
            uploadRoi(renderer,*frame,uploaded);
        };
        if(newFrame||!contains(uploaded,needed))retainRoi(needed);
        // Upload runs on the GPU while the CPU prepares. Complete fence/acquire
        // waits BEFORE the final motion snapshot, keeping at most one draw queued.
        const bool prepared=renderer.prepare_frame();
        if(prepared){
            refreshWarp();
            Rect lateNeeded=o.roi?sourceRoi(frame->width,frame->height,lens,rot,o.fov,aspect,0.01):Rect{0,0,frame->width,frame->height};
            if(!contains(uploaded,lateNeeded)){
                // A reversal during a long driver wait escaped the guard band.
                // Full upload is a rare fallback that also covers newer rates.
                retainRoi({0,0,frame->width,frame->height});
                refreshWarp();
            }
        }
        roiFraction=double(uploaded.w)*uploaded.h/(double(frame->width)*frame->height);
        imu_demo::RenderParams p;for(int row=0;row<3;row++)for(int col=0;col<3;col++)p.target_to_source[row*3+col]=float(rot(row,col));
        p.fx=float(lens.fx);p.fy=float(lens.fy);p.cx=float(lens.cx);p.cy=float(lens.cy);for(int i=0;i<4;i++)p.k[i]=float(lens.k[i]);p.theta_max_radians=float(lens.thetaMax);p.output_fov_degrees=float(o.fov);p.valid_radius_pixels=float(lens.validRadius);
        gain=camera.gainState();
        p.brightness_gain=float(o.brightness);p.show_overlay=true;
        p.compensation_mode=int(o.warpMode);
        p.camera_latency_ms=float(o.latency);p.prediction_ms=float(o.prediction);
        p.hardware_gain=gain.supported?gain.value:-1;
        if(!o.screenshot.empty()&&!screenshotTaken&&t-start>2){parentDirectory(o.screenshot);renderer.request_screenshot(o.screenshot);screenshotTaken=true;}
        poseToRenderCallMs=(cameraSteadySeconds()-t)*1000;
        if(prepared&&renderer.render(p)){
            drawCount++;if(!newFrame)synthCount++;
            const double submitted=renderer.stats().last_submit_host_seconds;
            poseToSubmitMs=(submitted-t)*1000;
            submitIntervalMs=lastSubmitTime>0?(submitted-lastSubmitTime)*1000:0;
            lastSubmitTime=submitted;
        }
        if(!prepared)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        // Submit the main view first. The diagnostic window consumes the same
        // latest capture, never opens the camera again, and skips a busy GPU /
        // swapchain instead of waiting for another display refresh.
        if(raw&&raw->frame_ready()){
            const auto rawSize=raw->framebuffer_size();
            if(rawDrawnSequence!=frame->sequence||rawDrawnBrightness!=o.brightness||rawDrawnSize!=rawSize){
                try {
                    // Acquire before doing a full-frame staging copy. A busy
                    // diagnostic swapchain should not consume the main budget.
                    if(raw->prepare_frame(true)){
                    if(rawUploadedSequence!=frame->sequence){
                        raw->upload_full_frame(frame->width,frame->height,frame->rgba.data(),frame->sequence,frame->pixelFormat);
                        rawUploadedSequence=frame->sequence;
                    }
                    imu_demo::RenderParams rawParams;rawParams.raw_preview=true;
                    rawParams.brightness_gain=float(o.brightness);
                    if(raw->render(rawParams,true)){
                        rawDrawnSequence=frame->sequence;rawDrawnBrightness=o.brightness;
                        rawDrawnSize=rawSize;rawDrawCount++;
                    }
                    }
                } catch(const std::exception& e) {
                    std::cerr<<"Raw preview stopped: "<<e.what()<<'\n';raw.reset();
                }
            }
        }
        if(t-lastStats>=1){double span=t-lastStats;auto rs=renderer.stats();double fps=(drawCount-lastDrawCount)/span,cfps=(cameraCount-lastCameraCount)/span,irate=(is.packets-lastImuCount)/span;
            const char* state=active?"WARP ON":o.synthetic?"SYNTHETIC":!compensation?"WARP OFF":lastAge>=o.maxFrameAgeMs?"CAMERA STALE":!ts.initialized?"WAIT IMU":lastImuAge>=50?"IMU STALE":!ts.calibrated?"HOLD STILL 2s":!is.synced?"WAIT IMU SYNC":!historical?"WAIT POSE HISTORY":"WAIT IMU";
            std::ostringstream title;title<<std::fixed<<std::setprecision(1)<<"IMU Fisheye "<<fb.first<<'x'<<fb.second<<" | "<<"submit "<<fps<<"fps camera "<<cfps<<"fps | "<<(o.uncapped?"UNCAPPED":"PACED")<<" "<<o.hz<<"Hz | GPU draw "<<rs.gpu_ms<<"ms | "<<state<<" | MODE "<<int(o.warpMode)<<' '<<warpModeName(o.warpMode)<<" | BRIGHT "<<std::setprecision(2)<<o.brightness<<"x DELAY "<<std::setprecision(0)<<o.latency<<"ms PRED "<<o.prediction<<"ms | GAIN "<<(gain.supported?std::to_string(gain.value):"N/A")<<(gain.pending?" PENDING":gain.error.empty()?"":" ERROR");renderer.set_title(title.str());
            std::cout<<title.str()<<" imu="<<int(irate)<<"Hz age="<<lastImuAge<<"ms rx_age="<<is.transportAgeMs<<"ms rtt="<<is.syncBestRttMs<<"ms sync="<<is.synced<<" camera_age="<<lastAge<<"ms"<<(is.error.empty()?"":" ERROR "+is.error)<<'\n';
            const double rawFps=(rawDrawCount-lastRawDrawCount)/span;
            if(raw){
                std::ostringstream rawTitle;rawTitle<<"RAW CAMERA "<<frame->width<<'x'<<frame->height
                    <<" | "<<std::fixed<<std::setprecision(1)<<rawFps<<"fps | no compensation / no dewarp | BRIGHT "
                    <<std::setprecision(2)<<o.brightness<<"x | V: close";
                raw->set_title(rawTitle.str());
            }
            metrics<<std::fixed<<std::setprecision(6)<<t-start<<','<<fps<<','<<cfps<<','<<rs.gpu_ms<<','<<rs.draw_ms<<','<<lastAge<<','<<lastAge+o.latency<<','<<lastImuAge<<','<<irate<<','<<roiFraction<<','<<synthCount<<','<<is.crcErrors<<','<<is.missing<<','<<is.syncRttMs<<','<<active<<','<<rs.validation_errors<<','<<frame->width<<','<<frame->height<<','<<fb.first<<','<<fb.second<<','<<o.brightness<<','<<o.latency<<','<<o.prediction<<','<<p.hardware_gain<<','<<gain.pending<<','<<bool(raw)<<','<<rawFps<<','<<(raw?raw->stats().gpu_ms:0)<<','<<(raw?raw->stats().uploaded_frames:0)<<','<<is.transportAgeMs<<','<<is.receiveGapMs<<','<<is.receiveBatchPackets<<','<<is.syncBestRttMs<<','<<is.syncUncertaintyMs<<','<<is.futureSamples<<','<<is.nonmonotonicSamples<<','<<rs.upload_gpu_ms<<','<<rs.cpu_frame_wait_ms<<','<<rs.cpu_upload_wait_ms<<','<<rs.cpu_upload_copy_ms<<','<<rs.cpu_acquire_ms<<','<<rs.cpu_present_ms<<','<<rs.uploaded_bytes<<','<<flowCpuMs<<','<<poseToRenderCallMs<<','<<o.uncapped<<','<<frame->sequence<<','<<cameraSkippedFrames<<','<<frame->sourceTimestampValid<<','<<frame->sourceTimestampSeconds<<','<<frame->hostReceiptSeconds<<','<<frame->rgbaCopyMs<<','<<is.overrunPackets<<','<<is.polledPackets<<','<<is.deviceDrops<<','<<int(o.warpMode)<<','<<o.hz<<','<<wakeLatenessMs<<','<<schedule.skipped()<<','<<poseToSubmitMs<<','<<submitIntervalMs<<','<<rs.submitted_frames<<','<<(frame->hostPublishSeconds>0?(frame->hostPublishSeconds-frame->hostReceiptSeconds)*1000:-1)<<','<<(frame->pixelFormat==imu_demo::PixelFormat::Bgra8)<<'\n';metrics.flush();lastStats=t;lastDrawCount=drawCount;lastCameraCount=cameraCount;lastImuCount=is.packets;lastRawDrawCount=rawDrawCount;
        }
    }
    renderer.wait_for_frame();auto rs=renderer.stats();std::cout<<"FINAL submitted="<<rs.submitted_frames<<" uploaded="<<rs.uploaded_frames<<" repeat-reprojected="<<synthCount<<" validation_errors="<<rs.validation_errors<<"\n";return rs.validation_errors?3:0;
}catch(const std::exception& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}}
