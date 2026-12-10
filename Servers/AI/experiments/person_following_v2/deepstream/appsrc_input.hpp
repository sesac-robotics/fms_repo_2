#include <gst/app/gstappsrc.h>
#include <atomic>
#include <array>
#include <map>
#include <mutex>
#include <thread>
#include <sys/socket.h>
#include <poll.h>
#include <vector>
// Linux little-endian fixed wire header, seven uint64 fields:
// magic, session epoch, input sequence, camera frame ID (UINT64_MAX unknown),
// reported capture ns (0 unknown), host receive monotonic ns, JPEG length.
// PTS is an opaque join token, not exposure time.
struct InputFrame {guint64 epoch,sequence,camera_id,capture_ns,receive_ns,pts;};
struct AppInput {
    static constexpr guint64 magic=0x325646504a504547ULL;
    GstElement* source;int fd;guint64 epoch;
    std::atomic<bool> stop{false},ended{false},failed{false};
    std::atomic<unsigned> accepted{0};
    std::mutex mutex;std::map<guint64,InputFrame> provenance;
    std::thread worker;
    AppInput(GstElement* element,int descriptor,guint64 session):source(element),fd(descriptor),epoch(session){}
    bool exact(void* destination,size_t size){
        auto* out=static_cast<char*>(destination);
        auto deadline=g_get_monotonic_time()+1000000;
        while(size && !stop){
            pollfd descriptor{fd,POLLIN,0};int available=poll(&descriptor,1,50);
            if(available<0)return false;
            if(!available){if(g_get_monotonic_time()>deadline)return false;continue;}
            auto count=recv(fd,out,size,0);if(count<=0)return false;
            out+=count;size-=count;
        }return size==0;
    }
    bool lookup(guint64 pts,InputFrame& result){
        std::lock_guard<std::mutex> guard(mutex);
        auto found=provenance.find(pts);if(found==provenance.end())return false;
        result=found->second;provenance.erase(found);return true;
    }
    void start(){worker=std::thread([this]{
        guint64 previous=0;bool first=true;
        while(!stop){
            std::array<guint64,7> header;
            if(!exact(header.data(),sizeof(header)))break;
            if(header[0]!=magic||header[1]!=epoch||(!first&&header[2]<=previous)
                    ||header[2]>1000000000000ULL||!header[6]||header[6]>4*1024*1024){failed=true;break;}
            std::vector<unsigned char> payload(header[6]);
            if(!exact(payload.data(),payload.size())){failed=true;break;}
            previous=header[2];first=false;
            InputFrame frame{header[1],header[2],header[3],header[4],header[5],(header[2]+1)*1000000ULL};
            {std::lock_guard<std::mutex> guard(mutex);
             while(provenance.size()>=256)provenance.erase(provenance.begin());
             provenance[frame.pts]=frame;}
            auto* buffer=gst_buffer_new_allocate(nullptr,payload.size(),nullptr);
            gst_buffer_fill(buffer,0,payload.data(),payload.size());
            GST_BUFFER_PTS(buffer)=frame.pts;GST_BUFFER_DTS(buffer)=GST_CLOCK_TIME_NONE;
            if(gst_app_src_push_buffer(GST_APP_SRC(source),buffer)!=GST_FLOW_OK){failed=true;break;}
            ++accepted;
        }
        ended=true;gst_app_src_end_of_stream(GST_APP_SRC(source));
    });}
    ~AppInput(){stop=true;shutdown(fd,SHUT_RD);if(worker.joinable())worker.join();}
};
