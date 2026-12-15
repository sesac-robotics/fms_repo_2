#include <condition_variable>
#include <thread>
#include <optional>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>
// Task-owned nonblocking UNIX datagram endpoint. No file polling or SDK pointers.
// Peer must drain latest-only and invalidate on process exit/receive freshness.
struct LatestPush {
    std::mutex mutex; std::condition_variable ready;
    std::optional<std::string> pending; bool stop=false;
    int fd=-1; std::thread worker;
    explicit LatestPush(int descriptor):fd(descriptor),worker([this]{
        std::unique_lock<std::mutex> lock(mutex);
        while(true){
            ready.wait(lock,[this]{return stop||pending.has_value();});
            if(stop)return;
            auto value=std::move(*pending);pending.reset();lock.unlock();
            // Drop on socket backlog; never block streaming or accumulate retries.
            send(fd,value.data(),value.size(),MSG_DONTWAIT|MSG_NOSIGNAL);
            lock.lock();
        }
    }){}
    void offer(std::string value){
        if(value.size()>4096)return;
        std::lock_guard<std::mutex> lock(mutex);pending=std::move(value);ready.notify_one();
    }
    ~LatestPush(){ {std::lock_guard<std::mutex> lock(mutex);stop=true;ready.notify_one();}worker.join(); }
};
static bool valid_geometry(double x,double y,double w,double h,double fw,double fh,double confidence){
    return std::isfinite(x)&&std::isfinite(y)&&std::isfinite(w)&&std::isfinite(h)
        &&std::isfinite(confidence)&&confidence>=0&&confidence<=1
        &&fw>0&&fh>0&&x>=0&&y>=0&&w>0&&h>0&&x+w<=fw&&y+h<=fh;
}
static bool tracked_id(unsigned long long id){return id!=~0ULL;}
