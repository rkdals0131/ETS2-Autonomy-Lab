#pragma once
// Render-thread interval setting for the snowymoon proxy (dxgi.dll) next to sensor
// camera renders. Static analysis only (research/snowymoon/sensor_coexistence.md,
// 2026-10-22); not verified in a game session. Off by default. The proxy code is
// never patched: this file only reads and writes the proxy data.
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace ot::proxy {
// Every proxy-internal number lives here. RVAs are relative to the proxy image
// (dxgi.dll, base 0x180000000 in the analysis) of the one pinned build below; any
// other build is rejected by the sha256 before a byte is written. The pinned build
// is snowymoon v2.5.15 (2026-11-21) on game 1.62.3.3; the values and the
// 2026-10-22 build's ones are in research/snowymoon/v2.5.15.md §3.2 and §6.
// Section numbers are sensor_coexistence.md's.
struct Layout {
    // sensor_coexistence.md section 4.2 item 2.
    static constexpr const char* sha256="eacf5af9c08d51281f3e0c5d86e6d2bbe021a066dc275d964e8c43c1a00a0372";
    // Section 3.1 and 3.3 item 1: the draw bodies per-frame re-copy, reproduced in Gate::enter.
    static constexpr uint32_t aa_copy=0xC7906C;      // u32, copy of aa_source (0 = effects off; 1 TAA, 2 TAA Clarity, 3 DLAA, 4..6 DLSS Q/B/P)
    static constexpr uint32_t frame_copy=0xC79070;   // u32, frame number of the last re-copy
    static constexpr uint32_t frame_source=0xC2E118; // u32, frame number, incremented by the frame bracket
    static constexpr uint32_t record_frame=0xCD08F0; // u32, frame_source when the frame's camera record was last written
    static constexpr uint32_t aa_source=0xA3E840;    // u32, configuration value (restore value, 3.3 item 2)
    static constexpr uint32_t flag_a_source=0xC788BF, flag_a=0xC78EBD; // u8, copied with the re-copy
    static constexpr uint32_t flag_b_source=0xC788F6, flag_b=0xC78EBE; // u8, copied with the re-copy
    // Section 3.3 item 5 and 4.1: the scene-pass ring the render thread consumes in order.
    // v2.5.15.md §4.1: the push 0x84530 no longer skips a key already in the ring; a push
    // with the last entry's position and view overwrites that entry instead of adding one
    // (its push count goes 1, 2; from 3 on nothing is written), with key and skip flag reset.
    static constexpr uint32_t ring_keys=0xC79088;    // u64 key per entry: a per-frame address, not our pass pointer (game run 2026-10-22)
    static constexpr uint32_t ring_position=0xC79090;// 3 x f32 camera position per entry (0x84530 param 2)
    static constexpr uint32_t ring_pushes=0xC79160;  // new: u32 pushes into the entry this frame (+0xE0; frame start 0x8F370 clears it)
    static constexpr uint32_t ring_skip=0xC7916C;    // u8 skip flag per entry (1 = consumer skips)
    static constexpr uint32_t ring_stride=0xF0;
    static constexpr uint32_t ring_capacity=20;
    static constexpr uint32_t ring_count=0xC7A35C;   // i32 entries recorded this frame
    static constexpr uint32_t ring_cursor=0xB0D8DC;  // i32 last entry 0x960D0 consumed (-1 at frame start)
    // Section 2.2: temporal history records keyed by (RT0 width, height, used last frame).
    static constexpr uint32_t current_record=0xC7A368; // u64 pointer to the record 0x960D0 chose
    static constexpr uint32_t records=0xC7C210;      // 20 records; +0x24 width, +0x28 height, +0x2C last frame
    static constexpr uint32_t record_stride=0x4190;
    static constexpr uint32_t record_count=20;
    // Section 4.2 item 4: values that must hold.
    static constexpr uint32_t installed=0xC78FEC;    // u32 == 1
    static constexpr uint32_t version=0xC7905C;      // u32 == expected_version (the game exe's file version minor)
    static constexpr uint32_t state_machine=0xB12748;// i32 <= 4 (4 = idle)
    static constexpr uint32_t expected_version=0x3E; // game 1.62 (0x3D was 1.61)
    // Section 4.2 item 3: .text bytes at these RVAs (32 bytes each).
    static constexpr uint32_t text_draw_body=0xA0D50, text_om_thunk=0x175E0;
    static constexpr std::array<uint8_t,32> draw_body_bytes={
        0x48,0x89,0x5C,0x24,0x08,0x48,0x89,0x6C,0x24,0x10,0x48,0x89,0x74,0x24,0x18,0x57,
        0x41,0x56,0x41,0x57,0x48,0x83,0xEC,0x30,0x8B,0x05,0xAA,0xD3,0xB8,0x00,0x41,0x8B};
    static constexpr std::array<uint8_t,32> om_thunk_bytes={
        0x48,0x89,0x5C,0x24,0x08,0x48,0x89,0x74,0x24,0x10,0x57,0x48,0x83,0xEC,0x20,0x48,
        0x8B,0x05,0x4A,0x44,0xC6,0x00,0x49,0x8B,0xF9,0x8B,0xDA,0x49,0x8B,0xF0,0x8B,0xD3};
};

struct Environment {
    uint8_t* base=nullptr;   // loaded proxy image; null when dxgi.dll is not loaded
    bool in_game_directory=false;
    std::string sha256;      // of the file the module was loaded from
};
// (address, size, write): the range is committed and readable (and writable if write).
using AccessCheck=std::function<bool(const void*,size_t,bool)>;
// Empty string when every pre-check of sensor_coexistence.md section 4.2 holds, else the reason.
std::string precheck(const Environment& environment,const AccessCheck& access);

enum class Owner { main,sensor };
class Gate {
public:
    struct Counters {
        std::atomic<uint64_t> enters{0},exits{0},binds_sensor{0},binds_main{0},lookup_miss{0},
            ring_flagged{0},ring_invalid{0},ring_max{0},nonidle_entries{0},recopies{0};
    };
    // Control thread. On failure nothing is written and reason() says why.
    // trace: read-only; bind() records owner changes and frame changes instead of writing.
    bool arm(const Environment& environment,const AccessCheck& access,bool trace=false);
    // Stop accepting binds. The caller must have waited for the render thread to
    // leave bind() before restore().
    void stop() noexcept {armed_.store(false);}
    void restore() noexcept;
    void disarm() noexcept {stop();restore();}
    bool armed() const noexcept {return armed_.load();}
    // Render thread, at every OMSetRenderTargets bind (game 0x2BB2D3). pass is the
    // sensor pass pointer for the ring match, 0 for main. miss: no named pass found.
    void bind(Owner owner,uintptr_t pass,bool miss) noexcept;
    const Counters& counters() const noexcept {return counters_;}
    std::string reason() const {return tripped_.load()?"proxy state changed during the run; gate stopped":reason_;}
    bool in_sensor() const noexcept {return in_sensor_.load();}
    bool tracing() const noexcept {return trace_;}
    // One row per change of owner, frame, ring cursor or history record while tracing. cursor/count/record are the
    // proxy's values at that bind; position is the entry at the cursor, last the newest entry.
    struct TraceRow {
        uint32_t frame;uint8_t owner;int8_t cursor,count,record;uint16_t width,height;uint32_t binds;
        float position[3],last[3];
    };
    static constexpr size_t trace_capacity=16384;
    // Control thread: rows recorded so far (the render thread appends until full).
    size_t trace_rows(TraceRow* out,size_t capacity) const noexcept;
private:
    void trace(Owner owner) noexcept;
    void enter(uintptr_t pass) noexcept;
    void leave() noexcept;
    void flag_ring(uintptr_t pass,uint32_t frame) noexcept;
    template<class T> T read(uint32_t rva) const noexcept;
    template<class T> void write(uint32_t rva,T value) noexcept;
    std::atomic<bool> armed_{false},in_sensor_{false},tripped_{false};
    uint8_t* base_=nullptr;
    std::string reason_="not enabled";
    // Render thread only: the last ring scan, to scan again only when something changed.
    // A v2.5.15 push may overwrite the last entry without changing the count, so
    // that entry's push count is part of what is compared.
    uintptr_t last_pass_=0;uint32_t last_frame_=0;int32_t last_count_=-1;uint32_t last_pushes_=0;
    Counters counters_;
    bool trace_=false;
    // Render thread only while tracing.
    Owner trace_owner_=Owner::main;uint32_t trace_frame_=0,trace_binds_=0;int32_t trace_cursor_=-2;uint64_t trace_record_=0;
    std::atomic<size_t> trace_size_{0};
    std::unique_ptr<TraceRow[]> trace_buffer_; // allocated by arm(trace)
};
}
