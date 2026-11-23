#pragma once
// When the camera rig rests its sensor views (docs/28 §11.23-11.24): for a number of presents
// after the last present where a rest condition was observed. Nothing rests before the
// condition has been observed once; the rig start is not an observation (core 0.64.1: the
// zero initial value rested every present numbered below 30).
#include <atomic>
#include <cstdint>

namespace ot {
class LastObserved {
public:
    void mark(uint64_t present) noexcept { at_.store(present); }
    // True for `frames` presents from the marked one on (the marked present included).
    bool within(uint64_t present,uint64_t frames) const noexcept {
        const auto at=at_.load();
        return at!=never && present>=at && present-at<frames;
    }
private:
    static constexpr uint64_t never=UINT64_MAX;
    std::atomic<uint64_t> at_{never};
};

// The proxy's frame number and frame camera record at consecutive selections (main thread).
// A selection is record-less when the frame moved on and the record did not; the first
// selection after reset() only takes the values, since there is nothing to compare with.
class ProxyRecordWatch {
public:
    bool recordless(uint32_t record,uint32_t frame) noexcept {
        const bool result=seen_ && record==record_ && frame!=frame_;
        record_=record;frame_=frame;seen_=true;
        return result;
    }
    void reset() noexcept { seen_=false; }
private:
    uint32_t record_=0,frame_=0;
    bool seen_=false;
};
}
