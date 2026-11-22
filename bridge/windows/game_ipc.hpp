#pragma once
#include "messages.hpp"
#include "windows_support.hpp"
#include "../../ot/include/ipc_reader.hpp"

namespace bridge {
// The core answered {"ok":false}; pipe and timeout failures stay std::runtime_error.
struct CoreError:std::runtime_error {using std::runtime_error::runtime_error;};
// Oldest ot_core.dll whose pipe commands this relay speaks.
inline constexpr std::string_view minimum_core_version="0.29.0";
json command(json request);
// Run before any other command so an outdated core fails with an install hint.
std::string require_core_version();
class Mapping {
    Handle file_;void* base_=nullptr;uint32_t capacity_=0,producer_=0;bool bundles_;uint64_t sequence_=0;
public:
    explicit Mapping(bool bundles):file_(OpenFileMappingW(FILE_MAP_ALL_ACCESS,FALSE,bundles?L"Local\\OT_Bundles":L"Local\\OT_State")),bundles_(bundles) {
        if(!file_.h) return;
        auto* header=static_cast<ot::RingHeader*>(MapViewOfFile(file_.h,FILE_MAP_ALL_ACCESS,0,0,64));
        if(!header) throw std::runtime_error("Cannot map IPC header");
        static constexpr char zero[8]{};const auto* magic=bundles?"OTBNDL01":"OTSTATE1";
        capacity_=header->bytes_per_slot;producer_=header->producer_pid;
        // The game creates the mapping (zero-filled) and then writes the header field by
        // field (transport.cpp: publish_bundle). While each field is still zero or already
        // its final value, the producer is starting: not available yet, retry later.
        const bool fields_ok[]{std::memcmp(header->magic,magic,8)==0,header->abi==1,header->slots==(bundles?ot::bundle_slots:ot::ring_slots),
            capacity_ && capacity_<=(bundles?ot::bundle_max_bytes:ot::slot_bytes) && (bundles || capacity_==ot::slot_bytes),producer_!=0};
        const bool fields_zero[]{std::memcmp(header->magic,zero,8)==0,header->abi==0,header->slots==0,capacity_==0,producer_==0};
        UnmapViewOfFile(header);
        bool valid=true,starting=true;
        for(size_t i=0;i<std::size(fields_ok);++i) {valid=valid && fields_ok[i];starting=starting && (fields_ok[i] || fields_zero[i]);}
        if(!valid && starting) {capacity_=producer_=0;return;}
        if(!valid) throw std::runtime_error("Unsupported game shared-memory ABI");
        const size_t size=64+(bundles?ot::bundle_slots:ot::ring_slots)*(size_t{64}+capacity_);
        base_=MapViewOfFile(file_.h,FILE_MAP_ALL_ACCESS,0,0,size);
        if(!base_) throw std::runtime_error("Cannot map IPC slots");
        // The caller owns OT_Bundles_Reader for this mapping's whole lifetime.
        // No other live consumer can own state 3; recover an interrupted copy.
        if(bundles_) for(uint32_t i=0;i<ot::bundle_slots;++i)
            InterlockedCompareExchange(&ot::bundle_slot(base_,capacity_,i)->state,0,3);
    }
    ~Mapping(){if(base_) UnmapViewOfFile(base_);}
    bool available() const {return base_!=nullptr;}
    DWORD producer() const {return producer_;}
    // The header's dropped count: payloads the game could not publish (OT_State: over 64 KiB).
    uint64_t dropped() const {
        return base_?static_cast<uint64_t>(InterlockedCompareExchange64(&static_cast<ot::RingHeader*>(base_)->dropped,0,0)):0;
    }
    bool read(Bytes& bytes) {
        const auto copy=[&](const char* data,uint32_t length) {bytes.assign(data,data+length);};
        return (bundles_?ot::read_bundle(base_,capacity_,sequence_,sequence_,copy):
            ot::read_state(static_cast<ot::Ring*>(base_),sequence_,sequence_,copy))>0;
    }
};
}
