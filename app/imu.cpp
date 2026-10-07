#include "imu.hpp"
#include <array>
#include <chrono>
#include <cstring>
#include <iomanip>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <termios.h>
#endif
namespace demo {
static double now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
#ifdef _WIN32
namespace {
// Operations own their event/storage until completion. Nonblocking drain plus
// EV_RXCHAR wakes on data instead of a timer. SYNC writes do not block reads.
class SerialPort {
    HANDLE fd_=INVALID_HANDLE_VALUE;
    OVERLAPPED rxWait_{},read_{},write_{};
    bool waiting_=false,writing_=false;
    DWORD events_=0;
    std::array<uint8_t,8> output_{};
    void cancelAndFinish(OVERLAPPED& operation){
        CancelIoEx(fd_,&operation);DWORD done=0;
        GetOverlappedResult(fd_,&operation,&done,TRUE);
    }
    bool finishEvent(){
        if(events_&EV_ERR){DWORD errors=0;COMSTAT status{};return ClearCommError(fd_,&errors,&status)!=FALSE;}
        return true;
    }
public:
    std::string error;
    ~SerialPort(){
        if(fd_!=INVALID_HANDLE_VALUE){
            if(waiting_)cancelAndFinish(rxWait_);
            if(writing_)cancelAndFinish(write_);
            CloseHandle(fd_);
        }
        for(HANDLE e:{rxWait_.hEvent,read_.hEvent,write_.hEvent})if(e)CloseHandle(e);
    }
    bool open(const std::string& name){
        fd_=CreateFileA(("\\\\.\\"+name).c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,
                        OPEN_EXISTING,FILE_FLAG_OVERLAPPED,nullptr);
        if(fd_==INVALID_HANDLE_VALUE){error="Cannot open "+name+" Windows error "+std::to_string(GetLastError());return false;}
        DCB d{};d.DCBlength=sizeof(d);
        if(!GetCommState(fd_,&d)){error="GetCommState failed";return false;}
        d.BaudRate=921600;d.ByteSize=8;d.Parity=NOPARITY;d.StopBits=ONESTOPBIT;d.fBinary=TRUE;
        d.fDtrControl=DTR_CONTROL_DISABLE;d.fRtsControl=RTS_CONTROL_DISABLE;
        d.fOutxCtsFlow=FALSE;d.fOutxDsrFlow=FALSE;d.fOutX=FALSE;d.fInX=FALSE;
        d.fDsrSensitivity=FALSE;d.fAbortOnError=FALSE;
        COMMTIMEOUTS timeout{MAXDWORD,0,0,0,20};
        if(!SetCommState(fd_,&d)||!SetCommTimeouts(fd_,&timeout)||!SetCommMask(fd_,EV_RXCHAR|EV_ERR)){
            error="Serial configuration failed Windows error "+std::to_string(GetLastError());return false;
        }
        if(!PurgeComm(fd_,PURGE_RXCLEAR)){error="Serial input purge failed";return false;}
        rxWait_.hEvent=CreateEventA(nullptr,TRUE,FALSE,nullptr);
        read_.hEvent=CreateEventA(nullptr,TRUE,FALSE,nullptr);
        write_.hEvent=CreateEventA(nullptr,TRUE,FALSE,nullptr);
        if(!rxWait_.hEvent||!read_.hEvent||!write_.hEvent){error="Serial event creation failed";return false;}
        return true;
    }
    int readBytes(uint8_t* p,int n){
        DWORD got=0;ResetEvent(read_.hEvent);
        if(!ReadFile(fd_,p,DWORD(n),&got,&read_)){
            if(GetLastError()!=ERROR_IO_PENDING)return -1;
            // MAXDWORD/0/0 returns available bytes, including zero. Only a
            // driver's asynchronous completion uses this bounded fallback.
            if(WaitForSingleObject(read_.hEvent,50)!=WAIT_OBJECT_0){cancelAndFinish(read_);return -1;}
            if(!GetOverlappedResult(fd_,&read_,&got,FALSE))return -1;
        }
        return int(got);
    }
    bool writeBytes(const uint8_t* p,int n){
        if(writing_){
            if(WaitForSingleObject(write_.hEvent,0)!=WAIT_OBJECT_0)return false;
            DWORD sent=0;
            if(!GetOverlappedResult(fd_,&write_,&sent,FALSE)||sent!=output_.size())error="Serial SYNC write failed";
            writing_=false;
        }
        if(!error.empty()||n!=int(output_.size()))return false;
        std::memcpy(output_.data(),p,output_.size());ResetEvent(write_.hEvent);DWORD sent=0;
        if(WriteFile(fd_,output_.data(),DWORD(output_.size()),&sent,&write_)){
            if(sent==output_.size())return true;
            error="Incomplete serial SYNC write";return false;
        }
        if(GetLastError()==ERROR_IO_PENDING){writing_=true;return true;}
        error="Serial SYNC write failed Windows error "+std::to_string(GetLastError());return false;
    }
    bool waitForData(DWORD timeout){
        if(!waiting_){
            ResetEvent(rxWait_.hEvent);events_=0;
            if(WaitCommEvent(fd_,&events_,&rxWait_))return finishEvent();
            if(GetLastError()!=ERROR_IO_PENDING)return false;
            waiting_=true;
        }
        DWORD result=WaitForSingleObject(rxWait_.hEvent,timeout);
        if(result==WAIT_TIMEOUT)return true;
        if(result!=WAIT_OBJECT_0)return false;
        DWORD unused=0;waiting_=false;
        if(!GetOverlappedResult(fd_,&rxWait_,&unused,FALSE))return false;
        return finishEvent();
    }
};
}
#endif
void ImuReader::run(){
    auto fail=[&](std::string e){std::lock_guard<std::mutex> l(mutex_);stats_.error=std::move(e);stats_.connected=false;};
    {std::lock_guard<std::mutex> l(mutex_);stats_={};}
#ifdef _WIN32
    SerialPort serial;
    if(!serial.open(port_)){fail(serial.error);return;}
    auto readBytes=[&](uint8_t* p,int n){return serial.readBytes(p,n);};
    auto writeBytes=[&](const uint8_t* p,int n){return serial.writeBytes(p,n);};
    auto waitForData=[&](int timeout){return serial.waitForData(DWORD(timeout));};
#else
    int fd=open(port_.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);if(fd<0){fail("Cannot open "+port_);return;}
    termios tty{};
    if(tcgetattr(fd,&tty)){close(fd);fail("Cannot read serial settings");return;}
    cfmakeraw(&tty);cfsetispeed(&tty,B921600);cfsetospeed(&tty,B921600);tty.c_cflag|=CLOCAL|CREAD;tty.c_cflag&=~CRTSCTS;
    if(tcsetattr(fd,TCSANOW,&tty)){close(fd);fail("Cannot configure serial port");return;}
    tcflush(fd,TCIFLUSH);
    auto readBytes=[&](uint8_t* p,int n)->int{int v=int(read(fd,p,n));return v<0&&(errno==EAGAIN||errno==EINTR)?0:v;};
    auto writeBytes=[&](const uint8_t* p,int n){return write(fd,p,n)==n;};
    auto waitForData=[&](int timeout){pollfd p{fd,POLLIN,0};int v=poll(&p,1,timeout);return (v>=0&&!(p.revents&(POLLERR|POLLHUP|POLLNVAL)))||(v<0&&errno==EINTR);};
#endif
    {std::lock_guard<std::mutex> l(mutex_);stats_.connected=true;}
    std::ofstream log;if(!log_.empty()){
        log.open(log_);log<<"host_time,mcu_time,receipt_time,gx,gy,gz,ax,ay,az,sequence,synced,transport_age_ms,sync_uncertainty_ms\n"<<std::setprecision(12);
    }
    struct PendingSync {uint32_t nonce;double sent;};
    std::deque<PendingSync> pending;
    ImuClockSync clock;
    std::vector<uint8_t> buffer;buffer.reserve(16384);uint8_t chunk[4096];
    double nextSync=0,lastMcu=0,lastMapped=0,lastReceipt=0;
    uint32_t nonce=0,lastSeq=0;bool haveSeq=false;
    while(running_){
        double t=now();
        while(!pending.empty()&&t-pending.front().sent>2)pending.pop_front();
        if(t>=nextSync){
            uint8_t msg[8]={'S','Y','N','C',0,0,0,0};++nonce;
            for(int i=0;i<4;i++)msg[4+i]=uint8_t(nonce>>(i*8));
            double sent=now();if(writeBytes(msg,8))pending.push_back({nonce,sent});
            // 400 B/s at 10 Hz provides short-RTT opportunities under load.
            nextSync=t+0.1;
        }
#ifdef _WIN32
        if(!serial.error.empty()){fail(serial.error);break;}
#endif
        int n=readBytes(chunk,sizeof(chunk));double receipt=now();
        if(n<0){fail("Serial read failed/disconnected");break;}
        if(n==0){
            int timeout=std::clamp(int(std::ceil((nextSync-now())*1000)),1,50);
            if(!waitForData(timeout)){fail("Serial receive event failed/disconnected");break;}
            continue;
        }
        {std::lock_guard<std::mutex> l(mutex_);stats_.hostReadBatches++;stats_.hostReadBytes+=n;}
        buffer.insert(buffer.end(),chunk,chunk+n);
        size_t pos=0;uint32_t samplesInBatch=0;
        while(buffer.size()-pos>=40){
            auto p=buffer.data()+pos;
            if(std::memcmp(p,"IMU1",4)||p[4]!=1){pos++;continue;}
            if(crc32(p,36)!=little(p+36,4)){pos++;std::lock_guard<std::mutex> l(mutex_);stats_.crcErrors++;continue;}
            pos+=40;uint32_t seq=uint32_t(little(p+8,4));double mcu=double(little(p+12,8))*1e-6;
            if(p[5]==2){
                auto request=std::find_if(pending.begin(),pending.end(),[&](const PendingSync& x){return x.nonce==seq;});
                if(request!=pending.end()){
                    double tx=double(little(p+20,8))*1e-6;
                    double rtt=receipt-request->sent-(tx-mcu);
                    bool accepted=clock.observe(request->sent,mcu,tx,receipt);pending.erase(request);
                    std::lock_guard<std::mutex> l(mutex_);stats_.syncReplies++;
                    if(accepted){
                        stats_.synced=clock.ready();stats_.offset=clock.offset();stats_.syncRttMs=rtt*1000;
                        stats_.syncBestRttMs=clock.bestRtt()*1000;stats_.syncUncertaintyMs=clock.uncertainty()*1000;
                    }else stats_.syncRejected++;
                }else{std::lock_guard<std::mutex> l(mutex_);stats_.syncRejected++;}
                continue;
            }
            if(p[5]!=1)continue;
            uint16_t flags=uint16_t(little(p+6,2));
            if((flags&0x11)!=0x11 || (flags&0x08))continue;
            if(haveSeq && mcu<lastMcu){
                clock.reset();tracker_.resetHistory();pending.clear();haveSeq=false;nextSync=0;lastMapped=0;
            }
            bool synced=clock.ready();
            double mapped=synced?mcu+clock.offset():receipt;
            Vec3 a,g;for(int i=0;i<3;i++){a[i]=int16_t(little(p+20+i*2,2))/8192.0;g[i]=int16_t(little(p+26+i*2,2))/16.4*pi/180;}
            ++samplesInBatch;
            {std::lock_guard<std::mutex> l(mutex_);
                stats_.packets++;
                // Cumulative counts retain one-sample events between the
                // renderer's much slower metrics snapshots. OVERRUN counts
                // observed flagged packets, not the number of lost samples.
                if(flags&0x20)stats_.overrunPackets++;
                if(flags&0x04)stats_.polledPackets++;
                if(haveSeq){uint32_t diff=seq-lastSeq;if(diff>1&&diff<100000)stats_.missing+=diff-1;}
                stats_.deviceDrops=uint16_t(little(p+34,2));stats_.flags=flags;stats_.synced=synced;
                stats_.lastReceiptTime=receipt;stats_.lastSampleTime=mapped;
                stats_.transportAgeMs=(receipt-mapped)*1000;
                if(synced&&mapped>receipt)stats_.futureSamples++;
                if(synced&&mapped<=lastMapped)stats_.nonmonotonicSamples++;
            }
            lastSeq=seq;lastMcu=mcu;haveSeq=true;
            if(synced && mapped>lastMapped){tracker_.update(mapped,a,g);lastMapped=mapped;}
            if(log){Vec3 gc=imuToCamera(g),ac=imuToCamera(a);log<<mapped<<','<<mcu<<','<<receipt<<','<<gc.x()<<','<<gc.y()<<','<<gc.z()<<','<<ac.x()<<','<<ac.y()<<','<<ac.z()<<','<<seq<<','<<synced<<','<<(receipt-mapped)*1000<<','<<clock.uncertainty()*1000<<'\n';}
        }
        if(samplesInBatch){
            std::lock_guard<std::mutex> l(mutex_);stats_.receiveBatchPackets=samplesInBatch;
            stats_.receiveGapMs=lastReceipt?(receipt-lastReceipt)*1000:0;lastReceipt=receipt;
        }
        if(pos)buffer.erase(buffer.begin(),buffer.begin()+pos);
        if(buffer.size()>8192)buffer.clear();
    }
#ifndef _WIN32
    close(fd);
#endif
    {std::lock_guard<std::mutex> l(mutex_);stats_.connected=false;}
}
}

