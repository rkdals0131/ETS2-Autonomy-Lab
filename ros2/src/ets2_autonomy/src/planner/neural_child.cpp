#include "planner/neural_child.hpp"
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <iostream>
#include <utility>

NeuralChild::NeuralChild(Settings settings,Publish publish,Clock clock)
    :settings_(std::move(settings)),publish_(std::move(publish)),clock_(std::move(clock)),thread_([this] {
        run();
        std::lock_guard lock(mutex_);
        finished_=true;wake_.notify_all();
    }) {}

NeuralChild::~NeuralChild() {
    // Finish an in-flight answer before LineProcess closes stdin. EOF lets the policy
    // finalize its gzip streams. A stuck ask must still unblock within launcher shutdown.
    {
        std::unique_lock lock(mutex_);
        stop_=true;wake_.notify_all();
        if(!wake_.wait_for(lock,std::chrono::seconds(1),[this]{return finished_;}) && process_)
            process_->terminate();
    }
    thread_.join();
}

void NeuralChild::offer(nlohmann::json scene,int64_t stamp_ns) {
    {
        std::lock_guard lock(mutex_);
        ++counts_.offered;
        if(pending_) ++counts_.dropped;
        pending_.emplace(std::move(scene),stamp_ns);
    }
    wake_.notify_one();
}

NeuralChild::Counts NeuralChild::counts() const {
    std::lock_guard lock(mutex_);
    return counts_;
}

nlohmann::json NeuralChild::answer_message(const std::string& line,int64_t stamp_ns,double t,int64_t sent_ns,int64_t answered_ns,const std::string& mode,
                                         const nlohmann::json& pose) {
    nlohmann::json out{{"kind","answer"},{"mode",mode},{"stamp_ns",stamp_ns},{"t",t},{"answer_ns",answered_ns},
                       {"solve_ms",std::round(double(answered_ns-sent_ns)/1e5)/10},{"latency_ms",std::round(double(answered_ns-stamp_ns)/1e5)/10}};
    if(!pose.is_null()) out["pose"]=pose;
    nlohmann::json a;
    try {a=nlohmann::json::parse(line);} catch(const std::exception& e) {out["error"]=std::string("answer does not parse: ")+e.what();return out;}
    if(!a.is_object()) {out["error"]="answer is not an object";return out;}
    for(const char* key:{"controls","lever","branch","traj","choice","policy_log","policy_step"}) if(a.contains(key)) out[key]=a.at(key);
    if(a.contains("solve_ms")) out["child_ms"]=a.at("solve_ms");
    return out;
}

bool NeuralChild::start() {
    uint64_t starts=0;
    {
        std::lock_guard lock(mutex_);
        starts=++counts_.starts;
    }
    auto log=settings_.log_file;
    if(starts>1) {
        const std::filesystem::path p(log);
        log=(p.parent_path()/(p.stem().string()+"."+std::to_string(starts)+p.extension().string())).string();
    }
    try {
        if(const auto dir=std::filesystem::path(log).parent_path();!dir.empty()) std::filesystem::create_directories(dir);
        auto process=std::make_shared<LineProcess>(settings_.command,log);
        {
            std::lock_guard lock(mutex_);
            process_=std::move(process);
        }
        std::cout<<"Neural policy child started ("<<settings_.mode<<"): "<<settings_.command<<" (stderr "<<log<<")"<<std::endl;
        publish_({{"kind","child"},{"state","started"},{"log",log}});
        return true;
    } catch(const std::exception& e) {
        std::cout<<"Neural policy child did not start: "<<e.what()<<"; again in "<<settings_.restart_s<<" s"<<std::endl;
        publish_({{"kind","child"},{"state","start_failed"},{"error",e.what()}});
        return false;
    }
}

void NeuralChild::run() {
    for(;;) {
        std::pair<nlohmann::json,int64_t> scene;
        std::shared_ptr<LineProcess> process;
        {
            std::unique_lock lock(mutex_);
            if(!process_) {
                for(int64_t now=clock_();!stop_ && now<next_start_ns_;now=clock_()) wake_.wait_for(lock,std::chrono::nanoseconds(next_start_ns_-now));
                if(stop_) return;
                lock.unlock();
                if(!start()) next_start_ns_=clock_()+int64_t(settings_.restart_s*1e9);
                continue;
            }
            wake_.wait(lock,[this] {return stop_ || pending_.has_value();});
            if(stop_) return;
            scene=std::move(*pending_);pending_.reset();
            process=process_;
        }
        const double t=scene.first.value("t",0.0);
        try {
            const auto text=scene.first.dump();
            const int64_t sent=clock_();
            const auto line=process->ask(text);
            const auto message=answer_message(line,scene.second,t,sent,clock_(),settings_.mode,scene.first.value("pose",nlohmann::json()));
            {
                std::lock_guard lock(mutex_);
                ++counts_.sent;++counts_.answered;
            }
            publish_(message);
        } catch(const std::exception& e) {
            bool stopping=false;
            {
                std::lock_guard lock(mutex_);
                ++counts_.sent;++counts_.failed;process_.reset();stopping=stop_;
            }
            if(stopping) return;
            std::cout<<"Neural policy child exited: "<<e.what()<<"; again in "<<settings_.restart_s<<" s"<<std::endl;
            publish_({{"kind","child"},{"state","exited"},{"error",e.what()}});
            next_start_ns_=clock_()+int64_t(settings_.restart_s*1e9);
        }
    }
}
