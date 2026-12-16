/// 검증 수준: 구성요소 시험
/// @covers proxy_gate.hpp
// Read-only proxy trace on a local image, without the game.
#include "proxy_gate.hpp"
#include <cstdio>
#include <cstring>
#include <vector>

using namespace ot::proxy;
using L=Layout;
namespace {
int failures=0;
#define CHECK(c) do{ if(!(c)){std::printf("FAIL %s:%d %s\n",__FILE__,__LINE__,#c);++failures;} }while(0)

struct Image {
    std::vector<uint8_t> memory=std::vector<uint8_t>(0xCD1000,0);
    template<class T> void set(uint32_t rva,T v) {std::memcpy(memory.data()+rva,&v,sizeof v);}
    Image() {
        std::memcpy(memory.data()+L::text_draw_body,L::draw_body_bytes.data(),32);
        std::memcpy(memory.data()+L::text_om_thunk,L::om_thunk_bytes.data(),32);
        set<uint32_t>(L::installed,1);set<uint32_t>(L::version,L::expected_version);
        set<uint32_t>(L::aa_source,2);
        set<int32_t>(L::state_machine,4);set<uint32_t>(L::frame_source,10);
    }
    Environment environment() {return {memory.data(),true,L::sha256};}
};
const AccessCheck read_only=[](const void*,size_t,bool write) {return !write;};

void precheck_branches() {
    Image image;
    CHECK(precheck(image.environment(),read_only).empty());
    {auto e=image.environment();e.base=nullptr;CHECK(!precheck(e,read_only).empty());}
    {auto e=image.environment();e.in_game_directory=false;CHECK(!precheck(e,read_only).empty());}
    {auto e=image.environment();e.sha256="d819c168";CHECK(!precheck(e,read_only).empty());}
    {auto e=image.environment();e.sha256.clear();CHECK(!precheck(e,read_only).empty());}
    for(const auto rva:{L::text_draw_body,L::text_om_thunk,L::text_draw_body+31,L::text_om_thunk+31}) {
        Image bad;bad.memory[rva]^=0xFF;CHECK(!precheck(bad.environment(),read_only).empty());
    }
    {Image bad;bad.set<uint32_t>(L::installed,0);CHECK(!precheck(bad.environment(),read_only).empty());}
    {Image bad;bad.set<uint32_t>(L::version,0x3C);CHECK(!precheck(bad.environment(),read_only).empty());}
    {Image bad;bad.set<uint32_t>(L::aa_source,7);CHECK(!precheck(bad.environment(),read_only).empty());}
    {Image ok;ok.set<uint32_t>(L::aa_source,4);CHECK(precheck(ok.environment(),read_only).empty());}
    {Image bad;bad.set<int32_t>(L::state_machine,5);CHECK(!precheck(bad.environment(),read_only).empty());}
    {Image ok;ok.set<int32_t>(L::state_machine,0);CHECK(precheck(ok.environment(),read_only).empty());}
    CHECK(!precheck(image.environment(),[](const void*,size_t,bool) {return false;}).empty());
    const auto base=image.memory.data();
    CHECK(!precheck(image.environment(),[&](const void* p,size_t,bool) {
        return p!=base+L::records;}).empty());
    // arm() writes nothing on a failed pre-check.
    Image bad;bad.memory[L::text_om_thunk]^=1;const auto before=bad.memory;
    Gate gate;CHECK(!gate.arm(bad.environment(),read_only));CHECK(!gate.armed());CHECK(!gate.reason().empty());
    CHECK(bad.memory==before);
}
void unarmed_is_inert() {
    Image image;const auto before=image.memory;
    Gate gate;gate.bind(Owner::sensor,false);gate.bind(Owner::main,true);
    CHECK(image.memory==before);CHECK(gate.counters().binds_sensor==0);
}
void pinned_build() {
    CHECK(std::strcmp(L::sha256,"eacf5af9c08d51281f3e0c5d86e6d2bbe021a066dc275d964e8c43c1a00a0372")==0);
    static_assert(L::expected_version==0x3E);
    Image image;auto e=image.environment();
    e.sha256="d819c16805a9a0ca17f34ef46cc445c5847f32308d10e69bf08f3c1b4779f4dc";
    CHECK(precheck(e,read_only).find("sha256")!=std::string::npos);
}
void trace_reads_only() {
    Image image;Gate gate;CHECK(gate.arm(image.environment(),read_only));
    image.set<int32_t>(L::ring_count,3);image.set<int32_t>(L::ring_cursor,1);
    for(int i=0;i<3;++i) image.set<float>(L::ring_position+i*L::ring_stride,10.0f*i);
    const uint32_t record=L::records+2*L::record_stride;
    image.set<uint64_t>(L::current_record,reinterpret_cast<uint64_t>(image.memory.data()+record));
    image.set<uint32_t>(record+0x24,1280);image.set<uint32_t>(record+0x28,720);
    const auto before=image.memory;
    gate.bind(Owner::sensor,false);gate.bind(Owner::sensor,false); // one row: same owner, same frame
    gate.bind(Owner::main,true);
    CHECK(image.memory==before);
    image.set<uint32_t>(L::frame_source,11);image.set<int32_t>(L::ring_cursor,-1);image.set<uint64_t>(L::current_record,0);
    const auto changed=image.memory;
    gate.bind(Owner::main,true); // frame change: a row
    gate.bind(Owner::main,true); // nothing changed: no row
    CHECK(image.memory==changed);
    image.set<int32_t>(L::ring_cursor,0);gate.bind(Owner::main,true); // cursor moved: a row
    std::vector<Gate::TraceRow> rows(Gate::trace_capacity);
    rows.resize(gate.trace_rows(rows.data(),rows.size()));
    CHECK(rows.size()==4);
    if(rows.size()==4) {
        CHECK(rows[0].owner==1 && rows[0].cursor==1 && rows[0].count==3 && rows[0].record==2);
        CHECK(rows[0].width==1280 && rows[0].height==720 && rows[0].position[0]==10.0f && rows[0].last[0]==20.0f);
        CHECK(rows[1].owner==0 && rows[1].binds==2 && rows[1].frame==10);
        CHECK(rows[2].frame==11 && rows[2].cursor==-1 && rows[2].record==-1 && rows[2].position[0]==0.0f);
        CHECK(rows[3].cursor==0 && rows[3].position[0]==0.0f && rows[3].binds==2);
    }
    CHECK(gate.counters().binds_sensor==2);
}
}

int main() {
    precheck_branches();unarmed_is_inert();pinned_build();trace_reads_only();
    std::puts(failures?"proxy gate test FAILED":"proxy gate test passed");
    return failures?1:0;
}
