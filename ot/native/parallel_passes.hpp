#pragma once
#include "ot.hpp"
#include "pass_stream.hpp"
#include "hook_support.hpp"
#include "parallel_loop.hpp"
#include "pool_guard.hpp"
#include "proxy_passes.hpp"
#include <array>
#include <string>
#include <unordered_map>
#include <safetyhook.hpp>

namespace ot {
// docs/28 M3a/M3b: type 1 render passes are deferred from 0x22DFD0 and recorded
// at the end of the pass loop in 0x22E7B0 (0x22F23F): on the main thread in the
// original order (serial), or on engine workers through parallel_loop_task_t,
// one pass at a time (ticket order or one lock), or at the same time with the
// engine's shared allocators guarded (concurrent, M3c). Recording a pass twice is not possible: pass
// callbacks consume per-pass state (0x1551700 asserts on an empty blit pair
// array the second time), so there is no same-frame shadow recording.
class ParallelPasses {
public:
    enum class Mode : int {off=0,serial=1,parallel=2,alternate=3};
    struct Options {
        loop::Order order=loop::Order::ticket; // locked: free order under one lock (M3b-2); concurrent: M3c
        unsigned executors=0;      // 0: worker count + 1, as the engine's own loops
        bool accept_foreign=false; // ticket only: run beside foreign code patches
        bool report_only=false;    // alternate: report a suspect verdict instead of turning off
        bool proxy_check=false;    // serial: hook the snowymoon proxy and compare its hand-over (multicore.md §8 S2)
        bool split=true;           // concurrent: cut large draw batches into parts for idle executors (§11.18)
    };
    // docs/28 §5 environment gate inputs: hooks of this DLL (absolute ranges),
    // patches the user accepted (RVA, size) and the recording closure (RVAs).
    struct GateInputs {
        CodeRanges ours;
        std::vector<std::pair<uintptr_t,size_t>> accepted;
        std::vector<uintptr_t> closure;
    };
    ParallelPasses()=default;
    void enable(Mode mode,const GateInputs& gate,const Options& options={});
    // Returns to the original path at a frame boundary, then disables hooks.
    void disable() noexcept;
    // false: a hook may still be returning through this object, so it and its module reference are kept.
    [[nodiscard]] bool close() noexcept;
    void sdk_frame(DWORD main_thread,bool paused) noexcept {main_thread_.store(main_thread);paused_.store(paused);}
    json status();
    bool active() const noexcept {return requested_.load()!=0;}
    ~ParallelPasses();
private:
    using Execute=void(*)(uintptr_t,uintptr_t,uintptr_t,void*);
    using Allocate=uint32_t*(*)(passes::CmdStorage*,uint64_t);
    struct Deferred {uintptr_t builder,value,pass;passes::Splice splice;uint64_t key;std::string name,space,raw;};
    struct Timing {
        uint64_t count=0,total=0,maximum=0;
        void add(uint64_t ticks) noexcept {++count;total+=ticks;if(ticks>maximum) maximum=ticks;}
        json snapshot() const {return {{"count",count},{"total_ticks",total},{"max_ticks",maximum}};}
    };
    struct KeyStats {
        std::string name,space,last_raw;
        uint64_t passes=0,ticks=0,max_ticks=0,dwords=0,raw_changes=0;
        uint64_t batch_calls=0,batch_ticks=0,batch_items=0,batch_sorts=0,batch_arrays=0;
    };
    struct Counters {
        uint64_t frames_off=0,frames_serial=0,frames_parallel=0,duplicate_frames=0,long_joins=0,deferred=0,marker=0,overflow=0;
        uint64_t wait_ticks=0,hold_ticks=0,parallel_join_ticks=0,parallel_pass_ticks=0;
        uint64_t splice_used=0,splice_fallback=0,orphaned=0;
        std::array<uint64_t,4> chunks{};      // storage records at deferral: 0,1,2,3+
        std::array<uint64_t,3> front{},back{}; // dwords before/after the body: 0, 4, other
        uint64_t frame_dwords=0,frame_ticks=0,largest_ticks=0,frames_measured=0;
        Timing join;
    };
    static void execute_detour(uintptr_t builder,uintptr_t value,uintptr_t pass,void* marker);
    static void join_callback(safetyhook::Context& context) noexcept;
    bool queue_pass(uintptr_t builder,uintptr_t value,uintptr_t pass,void* marker) noexcept;
    void join() noexcept;
    void latch() noexcept;
    struct ParallelFrame;
    static void parallel_body(void* capture,void* task);
    // summary_mode: -1 none, 0 serial, 1 parallel (alternate mode comparison).
    void record(const Deferred& item,uint64_t& frame_dwords,uint64_t& largest,int summary_mode,uint64_t frame);
    void turn_off(const std::string& reason) noexcept;
    bool device_matches() const noexcept;
    void pass_key(Deferred& item);
    bool quiescent() noexcept;
    json scan_text(const GateInputs& gate);
    void watch_code(const GateInputs& gate);
    bool code_unchanged() noexcept;

    std::mutex control_;
    safetyhook::InlineHook execute_hook_;
    safetyhook::MidHook join_hook_;
    PoolGuard guard_;
    ProxyPasses proxy_;
    std::atomic<Execute> original_{};
    Allocate allocate_{};
    uintptr_t base_{},device_{},device_vtable_{};
    HMODULE module_reference_{};
    uintptr_t module_begin_{},module_end_{};
    std::atomic<int> requested_{0};
    std::atomic<bool> frame_active_{false}; // a frame latched a non-off mode and has not joined
    std::atomic<DWORD> main_thread_{0};
    std::atomic<bool> paused_{true};
    // Main thread only (the deferral hook and the join both run there).
    Mode frame_mode_=Mode::off;     // effective mode of the latched frame (off, serial or parallel)
    int summary_mode_=-1;           // alternate: 0 serial frame, 1 parallel frame
    uint64_t frame_index_=0;        // non-off frames latched since enable
    Options options_{},frame_options_{};
    void** task_table_{};
    unsigned workers_=0;
    bool latched_=false,joining_=false;
    uint64_t latch_qpc_=0;
    uint32_t overflow_frames_=0,long_frames_=0;
    std::atomic<uint64_t> watch_qpc_{0};
    // First 32 bytes of the closure functions and of our hook sites at enable.
    std::vector<std::pair<uintptr_t,std::array<uint8_t,32>>> watched_;
    std::array<Deferred,1024> queue_{};
    size_t queued_=0;
    std::unordered_map<uint64_t,uint32_t> occurrences_;
    std::vector<uintptr_t> pointers_;
    std::vector<uint64_t> expected_;
    std::vector<uint32_t> dispatch_;
    // Shared with status().
    std::mutex stats_mutex_;
    Counters counters_;
    std::unordered_map<uint64_t,KeyStats> keys_;
    std::string reason_,error_;
    json gate_=nullptr;
    bool workers_allowed_=false;
    std::unordered_map<DWORD,uint64_t> thread_passes_;
    loop::Alternate alternate_;
    // The bound on a worker join (loop::JoinWatch): reports and turns the mode off.
    static void join_stalled(void* self) noexcept;
    loop::JoinWatch join_watch_{&join_stalled,this};
    std::atomic<uint64_t> join_frame_{0},join_stalls_{0};
    std::atomic<size_t> join_finished_{0},join_count_{0};
};
}
