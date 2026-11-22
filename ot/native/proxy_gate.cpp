#include "proxy_gate.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace ot::proxy {
namespace {
using L=Layout;
bool bytes_equal(const uint8_t* base,uint32_t rva,const std::array<uint8_t,32>& expected) {
    return std::memcmp(base+rva,expected.data(),expected.size())==0;
}
template<class T> T load(const uint8_t* base,uint32_t rva) {T v;std::memcpy(&v,base+rva,sizeof v);return v;}
std::string hex(uint32_t value) {char text[16];std::snprintf(text,sizeof text,"0x%X",value);return text;}
}
std::string precheck(const Environment& e,const AccessCheck& access) {
    if(!e.base) return "dxgi.dll is not loaded (no proxy; nothing to gate)";
    if(!e.in_game_directory) return "dxgi.dll is not the game bin/win_x64 copy";
    if(e.sha256!=L::sha256) return "dxgi.dll sha256 differs from the analyzed proxy ("+e.sha256+")";
    // Reads first: signatures and state values.
    const auto readable=[&](uint32_t rva,size_t size) {return access(e.base+rva,size,false);};
    if(!readable(L::text_draw_body,32) || !readable(L::text_om_thunk,32)) return "proxy .text is not readable";
    if(!bytes_equal(e.base,L::text_draw_body,L::draw_body_bytes)) return "proxy .text at "+hex(L::text_draw_body)+" differs";
    if(!bytes_equal(e.base,L::text_om_thunk,L::om_thunk_bytes)) return "proxy .text at "+hex(L::text_om_thunk)+" differs";
    for(const auto rva:{L::installed,L::version,L::aa_source,L::state_machine,L::frame_source,L::ring_count,
                        L::flag_a_source,L::flag_b_source})
        if(!readable(rva,4)) return "proxy data is not readable";
    if(load<uint32_t>(e.base,L::installed)!=1) return "proxy is not installed ("+hex(L::installed)+" != 1)";
    if(load<uint32_t>(e.base,L::version)!=L::expected_version) return "proxy game version value is not "+hex(L::expected_version);
    if(load<uint32_t>(e.base,L::aa_source)>6) return "proxy AA setting is outside 0..6";
    if(load<int32_t>(e.base,L::state_machine)>4 || load<int32_t>(e.base,L::state_machine)<0) return "proxy draw state is outside 0..4";
    // Writes: every location the gate may write must be a writable data page.
    const auto writable=[&](uint32_t rva,size_t size) {return access(e.base+rva,size,true);};
    if(!writable(L::aa_copy,4) || !writable(L::frame_copy,4) || !writable(L::flag_a,1) || !writable(L::flag_b,1) ||
       !writable(L::ring_skip,(L::ring_capacity-1)*L::ring_stride+1) ||
       !access(e.base+L::ring_keys,(L::ring_capacity-1)*L::ring_stride+8,false) ||
       !access(e.base+L::ring_pushes,(L::ring_capacity-1)*L::ring_stride+4,false))
        return "proxy data is not in writable pages";
    return {};
}
template<class T> T Gate::read(uint32_t rva) const noexcept {return load<T>(base_,rva);}
template<class T> void Gate::write(uint32_t rva,T value) noexcept {std::memcpy(base_+rva,&value,sizeof value);}

bool Gate::arm(const Environment& environment,const AccessCheck& access,bool trace) {
    stop();restore();
    auto why=precheck(environment,access);
    if(!why.empty()) {reason_=std::move(why);tripped_=false;base_=nullptr;return false;}
    base_=environment.base;reason_.clear();tripped_=false;
    in_sensor_=false;last_pass_=0;last_frame_=0;last_count_=-1;last_pushes_=0;
    trace_=trace;trace_owner_=Owner::main;trace_frame_=0;trace_cursor_=-2;trace_record_=0;trace_binds_=0;trace_size_.store(0);
    if(trace && !trace_buffer_) trace_buffer_=std::make_unique<TraceRow[]>(trace_capacity);
    for(auto* c:{&counters_.enters,&counters_.exits,&counters_.binds_sensor,&counters_.binds_main,&counters_.lookup_miss,
                 &counters_.ring_flagged,&counters_.ring_invalid,&counters_.ring_max,&counters_.nonidle_entries,&counters_.recopies})
        c->store(0);
    armed_.store(true);
    return true;
}
void Gate::restore() noexcept {
    if(base_ && in_sensor_.exchange(false)) {
        // Section 3.3 item 2: the configured value, not 1.
        write<uint32_t>(L::aa_copy,read<uint32_t>(L::aa_source));
        counters_.exits.fetch_add(1);
    }
}
void Gate::bind(Owner owner,uintptr_t pass,bool miss) noexcept {
    if(!armed_.load(std::memory_order_relaxed)) return;
    if(miss) counters_.lookup_miss.fetch_add(1,std::memory_order_relaxed);
    if(trace_) {
        (owner==Owner::sensor?counters_.binds_sensor:counters_.binds_main).fetch_add(1,std::memory_order_relaxed);
        trace(owner);
        return;
    }
    if(owner==Owner::sensor) {
        counters_.binds_sensor.fetch_add(1,std::memory_order_relaxed);
        enter(pass);
    } else {
        counters_.binds_main.fetch_add(1,std::memory_order_relaxed);
        leave();
    }
}
void Gate::enter(uintptr_t pass) noexcept {
    // A proxy no longer in the analyzed state: put the value back and stop.
    if(read<uint32_t>(L::installed)!=1 || read<uint32_t>(L::aa_source)>6) {
        tripped_.store(true);
        armed_.store(false);
        restore();
        return;
    }
    // Section 3.3 item 1: do the proxy re-copy first so a later draw does not undo the zero.
    const auto frame=read<uint32_t>(L::frame_source);
    if(read<uint32_t>(L::frame_copy)!=frame) {
        write<uint32_t>(L::frame_copy,frame);
        write<uint8_t>(L::flag_a,read<uint8_t>(L::flag_a_source));
        write<uint8_t>(L::flag_b,read<uint8_t>(L::flag_b_source));
        write<uint32_t>(L::aa_copy,read<uint32_t>(L::aa_source));
        counters_.recopies.fetch_add(1,std::memory_order_relaxed);
    }
    if(!in_sensor_.load()) {
        in_sensor_.store(true);
        counters_.enters.fetch_add(1,std::memory_order_relaxed);
        if(read<int32_t>(L::state_machine)!=4) counters_.nonidle_entries.fetch_add(1,std::memory_order_relaxed);
    }
    write<uint32_t>(L::aa_copy,0);
    flag_ring(pass,frame);
}
void Gate::trace(Owner owner) noexcept {
    ++trace_binds_;
    const auto frame=read<uint32_t>(L::frame_source);
    const auto cursor=read<int32_t>(L::ring_cursor);
    const auto record=read<uint64_t>(L::current_record);
    if(owner==trace_owner_ && frame==trace_frame_ && cursor==trace_cursor_ && record==trace_record_) return;
    const auto size=trace_size_.load(std::memory_order_relaxed);
    if(size>=trace_capacity) return;
    TraceRow row{};
    row.frame=frame;row.owner=owner==Owner::sensor;row.binds=trace_binds_;
    const auto count=read<int32_t>(L::ring_count);
    row.count=static_cast<int8_t>(std::clamp(count,-1,127));row.cursor=static_cast<int8_t>(std::clamp(cursor,-1,127));
    const auto entry=[&](int32_t i,float* out) {
        if(i>=0 && i<count && i<static_cast<int32_t>(L::ring_capacity))
            for(int k=0;k<3;++k) out[k]=read<float>(L::ring_position+i*L::ring_stride+k*4);
    };
    entry(cursor,row.position);entry(count-1,row.last);
    const auto first=reinterpret_cast<uint64_t>(base_+L::records);
    row.record=-1;
    if(record>=first && record<first+uint64_t{L::record_stride}*L::record_count && (record-first)%L::record_stride==0) {
        const auto rva=static_cast<uint32_t>(record-reinterpret_cast<uint64_t>(base_));
        row.record=static_cast<int8_t>((record-first)/L::record_stride);
        row.width=static_cast<uint16_t>(read<uint32_t>(rva+0x24));row.height=static_cast<uint16_t>(read<uint32_t>(rva+0x28));
    }
    trace_buffer_[size]=row;
    trace_size_.store(size+1,std::memory_order_release);
    trace_owner_=owner;trace_frame_=frame;trace_cursor_=cursor;trace_record_=record;trace_binds_=0;
}
size_t Gate::trace_rows(TraceRow* out,size_t capacity) const noexcept {
    if(!trace_buffer_) return 0;
    const auto size=std::min(trace_size_.load(std::memory_order_acquire),capacity);
    std::copy_n(trace_buffer_.get(),size,out);
    return size;
}
void Gate::leave() noexcept {
    if(in_sensor_.load()) restore();
}
void Gate::flag_ring(uintptr_t pass,uint32_t frame) noexcept {
    if(!pass) return;
    const auto count=read<int32_t>(L::ring_count);
    if(count<0 || count>static_cast<int32_t>(L::ring_capacity)) {counters_.ring_invalid.fetch_add(1,std::memory_order_relaxed);return;}
    // v2.5.15: a push of the same camera overwrites the last entry (new key, skip
    // flag 0) and only its push count tells, so that count is compared too.
    const auto pushes=count?read<uint32_t>(L::ring_pushes+(count-1)*L::ring_stride):0;
    if(pass==last_pass_ && frame==last_frame_ && count==last_count_ && pushes==last_pushes_) return;
    last_pass_=pass;last_frame_=frame;last_count_=count;last_pushes_=pushes;
    auto previous=counters_.ring_max.load(std::memory_order_relaxed);
    while(previous<static_cast<uint64_t>(count) && !counters_.ring_max.compare_exchange_weak(previous,count,std::memory_order_relaxed)) {}
    for(int32_t i=0;i<count;++i) {
        if(read<uint64_t>(L::ring_keys+i*L::ring_stride)!=pass) continue;
        const auto skip=L::ring_skip+i*L::ring_stride;
        if(read<uint8_t>(skip)==0) {write<uint8_t>(skip,1);counters_.ring_flagged.fetch_add(1,std::memory_order_relaxed);}
    }
}
}
