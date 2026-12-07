#pragma once
#include "messages.hpp"
#include "windows_support.hpp"
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <iostream>
#include <mutex>
#include <thread>

namespace bridge {
struct Latency {
    std::mutex mutex;std::deque<double> values;
    void add(uint64_t ping) {const double ms=(microseconds()-ping)/1000.0;std::lock_guard lock(mutex);if(values.size()==4096) values.pop_front();values.push_back(ms);}
    json snapshot() {std::vector<double> v;{std::lock_guard lock(mutex);v.assign(values.begin(),values.end());}
        if(v.empty()) return nullptr;std::sort(v.begin(),v.end());
        return {{"samples",v.size()},{"p50_ms",v[(v.size()-1)/2]},{"p95_ms",v[(v.size()-1)*95/100]},{"p99_ms",v[(v.size()-1)*99/100]},{"max_ms",v.back()}};
    }
};
// The newest two values; a push onto two drops the oldest. Each value keeps its push time
// (microseconds()) so a consumer can report how long it waited in the queue.
template<class T> class LatestQueue {
    struct Entry {T value;uint64_t pushed_us;};
    std::mutex mutex_;std::condition_variable ready_;std::deque<Entry> queue_;bool closed_=false;
    bool take(T& value,uint64_t* pushed_us) {
        if(queue_.empty()) return false;
        value=std::move(queue_.front().value);if(pushed_us) *pushed_us=queue_.front().pushed_us;queue_.pop_front();return true;
    }
public:
    bool push(T value,T* retired=nullptr) {
        bool dropped;
        {std::lock_guard lock(mutex_);dropped=queue_.size()==2;
            if(dropped) {if(retired) *retired=std::move(queue_.front().value);queue_.pop_front();}
            queue_.push_back({std::move(value),microseconds()});}
        ready_.notify_one();return dropped;
    }
    bool pop(T& value,uint64_t* pushed_us=nullptr) {std::lock_guard lock(mutex_);return take(value,pushed_us);}
    // Waits until a value arrives, close() is called or the timeout passes. The wake on push does
    // not depend on the system timer tick; the timeout does.
    bool pop_wait(T& value,std::chrono::milliseconds timeout,uint64_t* pushed_us=nullptr) {
        std::unique_lock lock(mutex_);
        ready_.wait_for(lock,timeout,[&]{return !queue_.empty() || closed_;});
        return take(value,pushed_us);
    }
    void clear() {std::lock_guard lock(mutex_);queue_.clear();}
    // Wakes every waiter now and from then on returns from pop_wait without waiting.
    void close() {{std::lock_guard lock(mutex_);closed_=true;}ready_.notify_all();}
};
// At most one buffer is copying, two are queued, and one is encoding. Return
// their storage after use instead of zero-initializing a new 24 MB bundle.
class ReadBuffers {
    std::mutex mutex_;std::vector<Bytes> free_;
public:
    Bytes take() {std::lock_guard lock(mutex_);if(free_.empty()) return {};auto b=std::move(free_.back());free_.pop_back();return b;}
    void put(Bytes b) {if(!b.capacity()) return;std::lock_guard lock(mutex_);free_.push_back(std::move(b));}
};
// Wake callbacks (queue close) run when the workers stop or one of them fails, so a worker
// blocked in a wait returns at once.
struct Workers {
    std::atomic<bool> alive{true},fatal{false};std::vector<std::jthread> threads;
    void wake_on_stop(std::function<void()> f) {
        if(!threads.empty()) throw std::logic_error("Workers::wake_on_stop after start");
        wake_.push_back(std::move(f));
    }
    void stop(){alive=false;wake();for(auto& t:threads) if(t.joinable()) t.join();}
    ~Workers(){stop();}
    template<class F> void start(F f) {threads.emplace_back([this,f]{
        try{f();}
        catch(const std::exception& e) {if(alive.exchange(false)) {fatal=true;std::cerr<<e.what()<<std::endl;wake();}}
    });}
private:
    std::vector<std::function<void()>> wake_;
    void wake() {for(const auto& f:wake_) f();}
};
}
