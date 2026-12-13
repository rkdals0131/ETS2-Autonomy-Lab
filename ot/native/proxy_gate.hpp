#pragma once
// Read-only camera history trace. See research/snowymoon/sensor_coexistence.md.
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace ot::proxy {
// Shared with the parallel pass recorder. Only snowymoon v2.5.15 (2026-11-21) on game 1.62.3.3.
struct Layout {
    static constexpr const char* sha256="eacf5af9c08d51281f3e0c5d86e6d2bbe021a066dc275d964e8c43c1a00a0372";
    static constexpr uint32_t aa_copy=0xC7906C; // CameraRig reads the current AA mode to pause sensors without mirrors.
    static constexpr uint32_t frame_source=0xC2E118; // u32, frame number, incremented by the frame bracket
    static constexpr uint32_t record_frame=0xCD08F0; // u32, frame_source when the frame's camera record was last written
    static constexpr uint32_t aa_source=0xA3E840;    // u32, configuration value
    static constexpr uint32_t ring_position=0xC79090;// 3 x f32 camera position per entry (0x84530 param 2)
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
// The recorder and trace both require the supported proxy layout.
std::string precheck(const Environment& environment,const AccessCheck& access);

enum class Owner { main,sensor };
class Gate {
public:
    struct Counters {
        std::atomic<uint64_t> binds_sensor{0},binds_main{0},lookup_miss{0};
    };
    bool arm(const Environment& environment,const AccessCheck& access);
    void stop() noexcept {armed_.store(false);}
    bool armed() const noexcept {return armed_.load();}
    void bind(Owner owner,bool miss) noexcept;
    const Counters& counters() const noexcept {return counters_;}
    const std::string& reason() const noexcept {return reason_;}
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
    template<class T> T read(uint32_t rva) const noexcept;
    std::atomic<bool> armed_{false};
    const uint8_t* base_=nullptr;
    std::string reason_="not enabled";
    Counters counters_;
    // Render thread only while tracing.
    Owner trace_owner_=Owner::main;uint32_t trace_frame_=0,trace_binds_=0;int32_t trace_cursor_=-2;uint64_t trace_record_=0;
    std::atomic<size_t> trace_size_{0};
    std::unique_ptr<TraceRow[]> trace_buffer_; // allocated by arm()
};
}
