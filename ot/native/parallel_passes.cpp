#include "parallel_passes.hpp"
#include "text_gate.hpp"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <Zydis.h>

namespace ot {
namespace {
std::atomic<ParallelPasses*> instance{};
std::atomic<uint32_t> callbacks{};
std::atomic<uint64_t> non_main_calls{};
// 1.62.3.3 sites, carried from the 1.61.1.1 ones docs/28 §2-§3 name through
// 1.61.1.9 (schema/<version>/rebase.json; for 1.62.3.3 checked against Ghidra
// decompiles of both builds, research/README.md 1.62.3.3). The game hash gate pins these; the
// signatures confirm the inspected bytes before any hook is created.
constexpr uintptr_t execute_rva=0x22DFD0,join_rva=0x22F23F,allocate_rva=0x294E40;
constexpr uintptr_t device_pointer_rva=0x36E7CF8,device_vtable_rva=0x2262BF8,storage_vtable_rva=0x224DBC8;
// Engine task manager (docs/28 §3.3, 0xBC36C0): table pointer, worker count,
// parallel_loop_task_t vtable, submit stub [0] and wait stub [3].
constexpr uintptr_t task_table_rva=0x3713158,worker_count_rva=0x30B04A0,loop_vtable_rva=0x223C888;
constexpr uintptr_t submit_stub_rva=0x16B5C0,wait_stub_rva=0x16B5F0;
// 0x22DFD0 prologue: mov [rsp+8],rbx; mov [rsp+18h],rsi; mov [rsp+10h],rdx; push rbp/rdi/r14; lea rbp,[rsp-80h]
constexpr std::array<uint8_t,24> execute_signature={0x48,0x89,0x5C,0x24,0x08,0x48,0x89,0x74,0x24,0x18,0x48,0x89,
    0x54,0x24,0x10,0x55,0x57,0x41,0x56,0x48,0x8D,0x6C,0x24,0x80};
// The pass loop's exit (0x22F23F: the loop end, the full storage array path and the empty-loop skip at
// 0x22EB4B all arrive here, as in 1.61.1.9): mov [rbp+898h],r15 then the tail storage setup.
constexpr std::array<uint8_t,21> join_signature={0x4C,0x89,0xBD,0x98,0x08,0x00,0x00,0x48,0x8D,0x85,0xA8,0x08,0x00,0x00,
    0x48,0x89,0x85,0x90,0x08,0x00,0x00};
// 0x294E40 prologue: mov [rsp+10h],rbx; push rsi; sub rsp,20h; mov rbx,rcx; mov rsi,rdx (1.61.1.9: [rsp+8], rdi).
constexpr std::array<uint8_t,16> allocate_prologue={0x48,0x89,0x5C,0x24,0x10,0x56,0x48,0x83,0xEC,0x20,0x48,0x8B,0xD9,0x48,0x8B,0xF2};
// true once every site of this file, pool_guard.cpp and proxy_passes.cpp is
// checked on the pinned build; false makes enable() refuse before any hook.
constexpr bool sites_ported=true;
constexpr std::array<std::pair<uintptr_t,uintptr_t>,3> device_slots={{{0x108,0x2B9B70},{0x120,0x2F14F0},{0x278,0x2BEC80}}};
// A single long join is a hitch (2026-10-23: 58.7 ms once when the sensor
// renders started); only a run of them turns the mode off.
constexpr uint64_t join_limit_ms=50,long_limit_frames=30,overflow_limit_frames=100;
// A worker join still running after this long reports and turns the mode off
// (loop::JoinWatch); as long as disable() waits for a frame boundary.
constexpr uint64_t join_stall_ms=2000;

uint64_t fnv(std::string_view text,uint64_t hash=1469598103934665603ull) noexcept {
    for(const auto c:text) {hash^=static_cast<uint8_t>(c);hash*=1099511628211ull;}
    return hash;
}
std::string engine_string(uintptr_t address) {
    std::array<char,96> buffer{};
    if(!address || !copy_memory(address,buffer.data(),buffer.size()-1)) return {};
    return std::string(buffer.data(),strnlen(buffer.data(),buffer.size()-1));
}
uint64_t ms_ticks(uint64_t ms) noexcept {return qpc_frequency()*ms/1000;}
bool relocates_call(const std::vector<uint8_t>& bytes) {
    ZydisDecoder decoder{};
    ZydisDecoderInit(&decoder,ZYDIS_MACHINE_MODE_LONG_64,ZYDIS_STACK_WIDTH_64);
    for(size_t offset=0;offset<bytes.size();) {
        ZydisDecodedInstruction instruction{};
        if(!ZYAN_SUCCESS(ZydisDecoderDecodeInstruction(&decoder,nullptr,bytes.data()+offset,bytes.size()-offset,&instruction)) ||
           instruction.meta.category==ZYDIS_CATEGORY_CALL) return true;
        offset+=instruction.length;
    }
    return false;
}
// A dxgi.dll loaded from the game folder is a proxy (snowymoon). Reported, not refused:
// M3a records on the main thread in the original order (docs/28 §3.4 5 concerns workers).
bool game_folder_dxgi() {
    const auto dxgi=GetModuleHandleW(L"dxgi.dll");
    if(!dxgi) return false;
    return module_path(dxgi).parent_path()==module_path(nullptr).parent_path();
}
const char* mode_name(int mode) {return mode==1?"serial":mode==2?"parallel":mode==3?"alternate":"off";}
std::string hex(uintptr_t value) {char text[24];std::snprintf(text,sizeof(text),"0x%llX",static_cast<unsigned long long>(value));return text;}
// Module name and offset of an address, following one anonymous jump stub.
std::string describe_target(uintptr_t address) {
    for(int hop=0;hop<3;++hop) {
        HMODULE owner{};
        if(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS|GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                              reinterpret_cast<LPCWSTR>(address),&owner) && owner)
            return module_path(owner).filename().string()+"+"+hex(address-reinterpret_cast<uintptr_t>(owner));
        std::array<uint8_t,14> code{};
        if(!copy_memory(address,code.data(),code.size())) break;
        if(code[0]==0xE9) {int32_t rel{};std::memcpy(&rel,&code[1],4);address=address+5+rel;}
        else if(code[0]==0xFF && code[1]==0x25) {int32_t rel{};std::memcpy(&rel,&code[2],4);
            if(!read_memory(address+6+rel,address)) break;}
        else break;
    }
    return "anonymous "+hex(address);
}
}

ParallelPasses::~ParallelPasses() {
    // Runtime calls close() before destruction; a failed close retains the object.
    join_watch_.close();
    execute_hook_.reset();join_hook_.reset();
    if(module_reference_) FreeLibrary(module_reference_);
}
bool ParallelPasses::device_matches() const noexcept {
    uintptr_t device{},vtable{};
    return read_memory(base_+device_pointer_rva,device) && device==device_ && read_memory(device,vtable) && vtable==device_vtable_;
}
void ParallelPasses::enable(Mode mode,const GateInputs& gate,const Options& options) {
    std::lock_guard lock(control_);
    if(mode==Mode::off) throw std::runtime_error("Use disable for off");
    // A build whose sites are not checked refuses every mode before anything is
    // read, hooked or installed; the engine's own pass order is untouched.
    if(!sites_ported) throw std::runtime_error("parallel_passes is not ported to the pinned game build");
    if(GetModuleHandleW(L"renderdoc.dll"))
        throw std::runtime_error("RenderDoc is loaded; restart ETS2 normally before enabling parallel_passes");
    base_=reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
    uintptr_t device{},vtable{};
    if(!read_memory(base_+device_pointer_rva,device) || !device || !read_memory(device,vtable))
        throw std::runtime_error("Render device is not available yet");
    if(vtable!=base_+device_vtable_rva) throw std::runtime_error("Render device is not the inspected DX11 device (-rdevice dx11 only)");
    for(const auto& [slot,rva]:device_slots) {
        uintptr_t entry{};
        if(!read_memory(vtable+slot,entry) || entry!=base_+rva) throw std::runtime_error("DX11 device vtable differs from docs/28 §2.4");
    }
    // The pool guard hooks 0x294E40 itself (§11.18); its original bytes were checked when it was installed.
    if(!guard_.installed() && std::memcmp(reinterpret_cast<const void*>(base_+allocate_rva),allocate_prologue.data(),allocate_prologue.size()))
        throw std::runtime_error("r_cmd_storage_t::allocate differs from the inspected build");
    const bool workers=mode==Mode::parallel || mode==Mode::alternate;
    if(workers) {
        void** table{};uint32_t count{};
        if(!read_memory(base_+task_table_rva,table) || !table || !read_memory(base_+worker_count_rva,count))
            throw std::runtime_error("Engine task manager is not available");
        if(reinterpret_cast<uintptr_t>(table[0])!=base_+submit_stub_rva || reinterpret_cast<uintptr_t>(table[3])!=base_+wait_stub_rva)
            throw std::runtime_error("Engine task manager table differs from docs/28 §3.3");
        if(count<1 || count>32) throw std::runtime_error("Engine worker count is outside 1-32");
        if(options.order!=loop::Order::ticket && options.accept_foreign) throw std::runtime_error("accept_foreign_hooks is allowed only with order=ticket");
        task_table_=table;workers_=count;
    }
    if(!execute_hook_) {
        if(instance.load() && instance.load()!=this)
            throw std::runtime_error("A previous parallel_passes instance is retained; restart ETS2");
        const auto execute_target=find_target(execute_signature,0,execute_rva);
        const auto join_target=find_target(join_signature,0,join_rva);
        if(!module_reference_) {
            if(!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,reinterpret_cast<LPCWSTR>(&join_callback),&module_reference_))
                throw std::runtime_error("Cannot retain ot_core while parallel_passes hooks are installed");
            module_begin_=reinterpret_cast<uintptr_t>(module_reference_);
            auto* dos=reinterpret_cast<IMAGE_DOS_HEADER*>(module_begin_);
            auto* nt=reinterpret_cast<IMAGE_NT_HEADERS64*>(module_begin_+dos->e_lfanew);
            module_end_=module_begin_+nt->OptionalHeader.SizeOfImage;
        }
        auto execute=safetyhook::InlineHook::create(execute_target,&execute_detour,safetyhook::InlineHook::StartDisabled);
        if(!execute) throw std::runtime_error("SafetyHook could not create the pass execution detour");
        auto join=safetyhook::MidHook::create(join_target,&join_callback,safetyhook::MidHook::StartDisabled);
        if(!join) {execute->reset();throw std::runtime_error("SafetyHook could not create the pass loop join hook");}
        // A suspended thread must not have a return address in a trampoline
        // without unwind metadata; the relocated prologues contain no CALL.
        if(relocates_call(execute->original_bytes()) || relocates_call(join->original_bytes())) {
            execute->reset();join->reset();
            throw std::runtime_error("parallel_passes detour cannot relocate an external CALL");
        }
        execute_hook_=std::move(*execute);
        join_hook_=std::move(*join);
        original_.store(execute_hook_.original<Execute>());
        allocate_=reinterpret_cast<Allocate>(base_+allocate_rva);
        instance.store(this);
    }
    device_=device;device_vtable_=vtable;
    // Report every foreign patch; worker modes (M3b+) refuse them (docs/28 §5).
    // Deferral stays on the main thread in the original order, so it runs
    // beside patches such as snowymoon's (2,200 frames, 2026-10-15).
    // Our own two hooks count as ours: switching serial -> parallel scans while
    // they are enabled (2026-10-22 refused free order as "foreign" otherwise).
    auto inputs=gate;
    inputs.ours.push_back({execute_hook_.target_address(),execute_hook_.target_address()+execute_hook_.original_bytes().size()});
    inputs.ours.push_back({join_hook_.target_address(),join_hook_.target_address()+join_hook_.original_bytes().size()});
    for(const auto& range:guard_.patched()) inputs.ours.push_back(range);
    auto scanned=scan_text(inputs);
    bool allowed=scanned.value("workers_allowed",false);
    const bool concurrent=workers && options.order==loop::Order::concurrent;
    // research/snowymoon/multicore.md §7: concurrent order runs beside the pinned
    // snowymoon proxy when its game patches are exactly the known ones and its
    // state hooks (plan B) are in place.
    if(concurrent && !allowed && game_folder_dxgi() && !scanned.contains("error")) {
        bool known=scanned.value("foreign",json::array()).size()>0 && scanned.value("accepted",json::array()).empty();
        for(const auto& item:scanned.value("foreign",json::array()))
            known&=ProxyPasses::known_patch(std::stoull(item.value("rva",std::string("0")),nullptr,16),item.value("size",size_t{0}));
        if(!known) scanned["proxy"]="foreign patches are not exactly the snowymoon set";
        else if(auto why=proxy_.install(base_,device);!why.empty()) scanned["proxy"]=why;
        else {allowed=true;scanned["proxy"]="snowymoon plan B";}
    }
    if(workers && !allowed) {
        // docs/28 §5: one pass at a time (ticket) may run beside foreign patches
        // only when asked explicitly; free order never does.
        if(options.order!=loop::Order::ticket || !options.accept_foreign)
            throw std::runtime_error("Foreign code patches are in the recording path (status gate); worker recording needs a clean .text"
                                     ", order=ticket with accept_foreign_hooks, or concurrent with the pinned snowymoon proxy"+
                                     (scanned.contains("proxy")?" (proxy: "+scanned["proxy"].get<std::string>()+")":std::string{}));
        for(const auto& item:scanned.value("foreign",json::array()))
            if(item.value("in_closure",false)) log("parallel_passes: accepting foreign patch "+item.dump());
    }
    {
        std::lock_guard stats(stats_mutex_);
        gate_=std::move(scanned);
        workers_allowed_=allowed;
    }
    if(requested_.load()==0) {
        std::lock_guard stats(stats_mutex_);
        counters_={};keys_.clear();thread_passes_.clear();alternate_.clear();
        non_main_calls=0;
    }
    // M3c: the pool lock and worker arenas are hooked only for concurrent
    // order, and before watch_code so their bytes are the watched baseline.
    if(concurrent) {
        guard_.install(base_);
        if(!guard_.enable()) {(void)guard_.disable();throw std::runtime_error("Cannot enable the M3c pool guard hooks");}
        // The proxy hooks stay like the guard: they only act in logged passes.
        if(proxy_.installed() && !proxy_.enable()) {(void)proxy_.disable();throw std::runtime_error("Cannot enable the snowymoon proxy hooks");}
        PoolGuard::set_split(options.split,proxy_.installed()?ProxyPasses::split_observer():nullptr);
    }
    // Otherwise the guard stays as it is: its hooks only act on executor threads
    // of concurrent frames, and patching code while a frame may be recording
    // hung the game once (§11.12). disable() and close() remove it at a frame boundary.
    // multicore.md §8 S2: serial frames with the proxy hooks only (no workers).
    if(options.proxy_check && !workers) {
        if(!game_folder_dxgi()) throw std::runtime_error("proxy_check needs the game-folder dxgi.dll (snowymoon)");
        if(auto why=proxy_.install(base_,device);!why.empty()) throw std::runtime_error("proxy_check: "+why);
        if(!proxy_.enable()) {(void)proxy_.disable();throw std::runtime_error("Cannot enable the snowymoon proxy hooks");}
    }
    if(requested_.load()==0) {guard_.clear_counters();proxy_.clear_counters();}
    options_=options;
    reason_.clear();error_.clear();
    // The join must be live before any pass can be deferred.
    if(!join_hook_.enabled() && !join_hook_.enable()) throw std::runtime_error("Cannot enable the pass loop join hook");
    if(!execute_hook_.enabled() && !execute_hook_.enable()) {
        (void)join_hook_.disable();
        throw std::runtime_error("Cannot enable the pass execution detour");
    }
    watch_code(gate);
    requested_.store(static_cast<int>(mode));
    log(std::string("parallel_passes enabled: ")+mode_name(static_cast<int>(mode))+", foreign text patches "+
        std::to_string(gate_.value("foreign",json::array()).size())+(game_folder_dxgi()?" (game-folder dxgi.dll present)":""));
}
void ParallelPasses::disable() noexcept {
    try {
        std::lock_guard lock(control_);
        requested_.store(0);
        if(!execute_hook_ && !join_hook_) return;
        // latch() publishes frame_active_ before reading requested_, so after
        // this wait no frame holds deferred passes and later frames latch off.
        const auto deadline=GetTickCount64()+2000;
        while(frame_active_.load() && GetTickCount64()<deadline) Sleep(1);
        if(frame_active_.load()) {
            error_="A deferring frame did not reach its join; hooks stay installed in off mode";
            log("parallel_passes: "+error_);
            return;
        }
        bool changed=false;
        if(execute_hook_.enabled()) {changed=true;if(!execute_hook_.disable()) error_="Pass execution detour disable failed";}
        if(join_hook_.enabled()) {changed=true;if(!join_hook_.disable()) error_="Join hook disable failed";}
        // The pool guard and proxy hooks stay: they act only on executors and
        // logged passes, and patching them out while the main thread records
        // passes in place crashed at the first off frame (2026-10-23 18:55, at
        // the ring cursor store, 0x2ED951 in this build, docs/28 §11.18). close() removes them.
        while(callbacks.load() && GetTickCount64()<deadline+2000) Sleep(1);
        if(changed) log("parallel_passes disabled"+(error_.empty()?std::string{}:": "+error_));
    } catch(...) {requested_.store(0);}
}
bool ParallelPasses::quiescent() noexcept {
    if(callbacks.load() || frame_active_.load()) return false;
    CodeRanges ranges;
    ranges.push_back({module_begin_,module_end_});
    ranges.push_back({execute_hook_.trampoline().address(),execute_hook_.trampoline().address()+execute_hook_.trampoline().size()});
    ranges.push_back({join_hook_.stub().address(),join_hook_.stub().address()+join_hook_.stub().size()});
    ranges.push_back({join_hook_.trampoline().address(),join_hook_.trampoline().address()+join_hook_.trampoline().size()});
    for(const auto& range:guard_.code()) ranges.push_back(range);
    for(const auto& range:proxy_.code()) ranges.push_back(range);
    return threads_outside(ranges) && callbacks.load()==0;
}
bool ParallelPasses::close() noexcept {
    disable();
    if(!execute_hook_ && !join_hook_) return true;
    if(guard_.enabled() && !guard_.disable()) return false;
    if(proxy_.enabled() && !proxy_.disable()) return false;
    if(execute_hook_.enabled() || join_hook_.enabled() || guard_.enabled() || proxy_.enabled()) return false;
    const auto deadline=GetTickCount64()+2000;
    do {
        if(quiescent()) {
            join_watch_.close();
            instance.store(nullptr);
            original_.store(nullptr);
            execute_hook_.reset();join_hook_.reset();guard_.reset();proxy_.reset();
            log("parallel_passes drained; trampolines released");
            return true;
        }
        Sleep(1);
    } while(GetTickCount64()<deadline);
    log("parallel_passes retained after drain timeout; restart ETS2 before DLL replacement");
    return false;
}
void ParallelPasses::turn_off(const std::string& reason) noexcept {
    requested_.store(0);
    try {
        std::lock_guard stats(stats_mutex_);
        if(reason_.empty()) reason_=reason;
    } catch(...) {}
    log("parallel_passes off: "+reason);
}

json ParallelPasses::scan_text(const GateInputs& gate) {
    const auto start=qpc_now();
    json report={{"workers_allowed",false},{"ours",json::array()},{"accepted",json::array()},{"foreign",json::array()}};
    try {
        auto* dos=reinterpret_cast<IMAGE_DOS_HEADER*>(base_);
        auto* nt=reinterpret_cast<IMAGE_NT_HEADERS64*>(base_+dos->e_lfanew);
        auto* sections=IMAGE_FIRST_SECTION(nt);
        const IMAGE_SECTION_HEADER* text{};const IMAGE_SECTION_HEADER* reloc_section{};
        const auto& reloc_dir=nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_BASERELOC];
        for(unsigned i=0;i<nt->FileHeader.NumberOfSections;++i) {
            if(!std::memcmp(sections[i].Name,".text",6)) text=&sections[i];
            if(reloc_dir.VirtualAddress>=sections[i].VirtualAddress &&
               reloc_dir.VirtualAddress<sections[i].VirtualAddress+sections[i].SizeOfRawData) reloc_section=&sections[i];
        }
        if(!text || !reloc_section) throw std::runtime_error("PE sections not found");
        std::ifstream file(module_path(nullptr),std::ios::binary);
        IMAGE_DOS_HEADER file_dos{};IMAGE_NT_HEADERS64 file_nt{};
        file.read(reinterpret_cast<char*>(&file_dos),sizeof(file_dos));
        file.seekg(file_dos.e_lfanew);file.read(reinterpret_cast<char*>(&file_nt),sizeof(file_nt));
        const auto size=std::min<size_t>(text->Misc.VirtualSize,text->SizeOfRawData);
        std::vector<uint8_t> image(size),relocations(reloc_dir.Size);
        file.seekg(text->PointerToRawData);file.read(reinterpret_cast<char*>(image.data()),size);
        file.seekg(reloc_section->PointerToRawData+(reloc_dir.VirtualAddress-reloc_section->VirtualAddress));
        file.read(reinterpret_cast<char*>(relocations.data()),relocations.size());
        if(!file) throw std::runtime_error("Cannot read the executable");
        const auto delta=static_cast<int64_t>(base_-file_nt.OptionalHeader.ImageBase);
        report["relocations_applied"]=gate::apply_dir64(image,text->VirtualAddress,relocations,delta);
        const auto* live=reinterpret_cast<const uint8_t*>(base_+text->VirtualAddress);
        std::vector<std::pair<uintptr_t,uintptr_t>> closure;
        for(const auto rva:gate.closure) {
            DWORD64 image_base{};
            if(const auto* entry=RtlLookupFunctionEntry(base_+rva,&image_base,nullptr))
                closure.push_back({entry->BeginAddress,entry->EndAddress});
            else closure.push_back({rva,rva+1});
        }
        bool foreign_in_closure=false,accepted_in_closure=false;
        for(const auto& [offset,length]:gate::diff_ranges(live,image.data(),size)) {
            const uintptr_t rva=text->VirtualAddress+offset;
            DWORD64 image_base{};
            const auto* entry=RtlLookupFunctionEntry(base_+rva,&image_base,nullptr);
            bool in_closure=false;
            for(const auto& [begin,end]:closure) in_closure|=gate::overlaps(rva,length,begin,end-begin);
            std::string bytes;
            for(size_t i=0;i<length && i<16;++i) {char b[4];std::snprintf(b,sizeof(b),"%02X",live[offset+i]);bytes+=b;}
            json item={{"rva",hex(rva)},{"size",length},{"function",entry?json(hex(entry->BeginAddress)):json(nullptr)},
                {"in_closure",in_closure},{"live",bytes}};
            if(live[offset]==0xE9 || (live[offset]==0xFF && live[offset+1]==0x25)) item["target"]=describe_target(base_+rva);
            bool ours=false,accepted=false;
            for(const auto& [begin,end]:gate.ours) ours|=gate::overlaps(base_+rva,length,begin,end-begin);
            for(const auto& [accepted_rva,accepted_size]:gate.accepted) accepted|=gate::overlaps(rva,length,accepted_rva,accepted_size);
            if(ours) report["ours"].push_back(std::move(item));
            else if(accepted) {accepted_in_closure|=in_closure;report["accepted"].push_back(std::move(item));}
            else {foreign_in_closure|=in_closure;report["foreign"].push_back(std::move(item));}
        }
        report["foreign_in_closure"]=foreign_in_closure;
        report["workers_allowed"]=report["foreign"].empty() && !accepted_in_closure;
    } catch(const std::exception& e) {report["error"]=e.what();}
    report["scan_ms"]=static_cast<double>(qpc_now()-start)*1000.0/static_cast<double>(qpc_frequency());
    return report;
}
void ParallelPasses::watch_code(const GateInputs& gate) {
    std::vector<uintptr_t> sites(gate.closure);
    sites.push_back(execute_rva);sites.push_back(join_rva);
    std::vector<std::pair<uintptr_t,std::array<uint8_t,32>>> watched;
    for(const auto rva:sites) {
        std::array<uint8_t,32> bytes{};
        if(copy_memory(base_+rva,bytes.data(),bytes.size())) watched.push_back({base_+rva,bytes});
    }
    std::lock_guard stats(stats_mutex_);
    watched_=std::move(watched);watch_qpc_.store(0);
}
// Main thread, at most once a second: a hook installed after the gate on a
// closure function or on our sites turns the mode off.
bool ParallelPasses::code_unchanged() noexcept {
    const auto now=qpc_now();
    if(now-watch_qpc_.load()<qpc_frequency()) return true;
    watch_qpc_.store(now);
    std::lock_guard stats(stats_mutex_);
    for(const auto& [address,bytes]:watched_) {
        std::array<uint8_t,32> current{};
        if(!copy_memory(address,current.data(),current.size()) || current!=bytes) {
            if(reason_.empty()) reason_="code changed at "+hex(address-base_);
            return false;
        }
    }
    return true;
}
void ParallelPasses::execute_detour(uintptr_t builder,uintptr_t value,uintptr_t pass,void* marker) {
    callbacks.fetch_add(1);
    auto* self=instance.load();
    const auto original=self?self->original_.load():nullptr;
    if(self && original && self->queue_pass(builder,value,pass,marker)) {callbacks.fetch_sub(1);return;}
    callbacks.fetch_sub(1);
    if(original) original(builder,value,pass,marker);
}
void ParallelPasses::join_callback(safetyhook::Context&) noexcept {
    callbacks.fetch_add(1);
    if(auto* self=instance.load()) self->join();
    callbacks.fetch_sub(1);
}
void ParallelPasses::latch() noexcept {
    if(queued_) {
        // A deferring frame ended without the join: its passes were compiled empty.
        std::lock_guard stats(stats_mutex_);
        ++counters_.orphaned;queued_=0;
    }
    frame_active_.store(true);
    auto mode=static_cast<Mode>(requested_.load());
    if(mode!=Mode::off && !device_matches()) {turn_off("render device changed (drain or -rdevice)");mode=Mode::off;}
    if(mode!=Mode::off && paused_.load()) mode=Mode::off;
    if(mode!=Mode::off && !code_unchanged()) {requested_.store(0);log("parallel_passes off: "+reason_);mode=Mode::off;}
    if(mode!=Mode::off && non_main_calls.load()) {turn_off("0x22DFD0 was called off the main thread");mode=Mode::off;}
    if(mode!=Mode::off && proxy_.enabled() && !proxy_.intact()) {turn_off("snowymoon proxy stopped or its device slots changed");mode=Mode::off;}
    summary_mode_=-1;
    if(mode==Mode::off) frame_active_.store(false);
    else {
        ++frame_index_;
        frame_options_=options_;
        if(mode==Mode::alternate) {summary_mode_=loop::Alternate::mode_of(frame_index_);mode=summary_mode_?Mode::parallel:Mode::serial;}
    }
    occurrences_.clear();
    frame_mode_=mode;latched_=true;latch_qpc_=qpc_now();
}
bool ParallelPasses::queue_pass(uintptr_t builder,uintptr_t value,uintptr_t pass,void* marker) noexcept {
    if(GetCurrentThreadId()!=main_thread_.load()) {++non_main_calls;return false;}
    if(joining_) return false;
    if(latched_ && qpc_now()-latch_qpc_>qpc_frequency()) {
        // No join for a second: a frame boundary passed without 0x22F23F.
        if(queued_) turn_off("deferred passes were not joined");
        latched_=false;frame_active_.store(false);
    }
    if(!latched_) latch();
    if(frame_mode_==Mode::off) return false;
    std::lock_guard stats(stats_mutex_);
    if(marker) {++counters_.marker;return false;}
    if(queued_==queue_.size()) {++counters_.overflow;return false;}
    uintptr_t vtable{};
    if(!read_memory(pass+0x2E8,vtable) || vtable!=base_+storage_vtable_rva) {++counters_.overflow;return false;}
    const auto& storage=*reinterpret_cast<const passes::CmdStorage*>(pass+0x2E8);
    const auto splice=passes::prepare_splice(storage);
    ++counters_.chunks[std::min<uint64_t>(storage.count,3)];
    if(splice.usable) ++counters_.front[splice.k==0?0:splice.k==4?1:2];
    auto& item=queue_[queued_++];
    item.builder=builder;item.value=value;item.pass=pass;item.splice=splice;
    ++counters_.deferred;
    // Keys are read here, on the main thread; workers never touch engine strings.
    pass_key(item);
    return true;
}
// Pass objects are pooled and reassigned every frame (docs/28 §2.8), so the
// key is (name, implementation space) plus its occurrence within the frame.
void ParallelPasses::pass_key(Deferred& item) {
    uintptr_t name{},space{};
    read_memory(item.pass+0x20,name);read_memory(item.pass+0xC0,space);
    item.name=engine_string(name);item.space=engine_string(space);
    item.raw=item.name+'/'+item.space;
    item.name=passes::normalize_name(item.name);item.space=passes::normalize_name(item.space);
    const auto base_key=fnv(item.space,fnv(item.name)^0x9E3779B97F4A7C15ull);
    item.key=base_key+occurrences_[base_key]++*0x100000001B3ull;
}
// Runs on the main thread (serial) or on an engine worker (parallel, one pass
// at a time). Scratch is thread-local; shared state is under stats_mutex_.
void ParallelPasses::record(const Deferred& item,uint64_t& frame_dwords,uint64_t& largest,int summary_mode,uint64_t frame) {
    thread_local std::vector<uint32_t> tail,body;
    auto* storage=reinterpret_cast<passes::CmdStorage*>(item.pass+0x2E8);
    const auto original=original_.load();
    const auto before=passes::total_dwords(*storage);
    const auto start=qpc_now();
    bool observed=false;
    PoolGuard::tally_begin();
    const bool spliced=passes::run_spliced(*storage,item.splice,tail,
        [&]{original(item.builder,item.value,item.pass,nullptr);},
        [&](passes::CmdStorage* target,uint64_t size){return allocate_(target,size);},
        [&](const passes::CmdStorage& recorded){
            if(summary_mode<0) return;
            passes::gather(recorded,0,item.splice.k,body);observed=true;
        });
    const auto ticks=qpc_now()-start;
    const auto batches=PoolGuard::tally_end();
    const auto dwords=passes::total_dwords(*storage)-before;
    frame_dwords+=dwords;largest=std::max(largest,ticks);
    const auto summary=observed?passes::summarize(body.data(),body.size()):passes::Summary{};
    std::lock_guard stats(stats_mutex_);
    ++(spliced?counters_.splice_used:counters_.splice_fallback);
    if(spliced) ++counters_.back[tail.empty()?0:tail.size()==4?1:2];
    auto& entry=keys_[item.key];
    if(!entry.passes) {entry.name=item.name;entry.space=item.space;}
    else if(entry.last_raw!=item.raw) ++entry.raw_changes;
    entry.last_raw=item.raw;
    ++entry.passes;entry.ticks+=ticks;entry.max_ticks=std::max(entry.max_ticks,ticks);entry.dwords+=dwords;
    entry.batch_calls+=batches.calls;entry.batch_ticks+=batches.ticks;entry.batch_items+=batches.items;
    entry.batch_sorts+=batches.sorts;entry.batch_arrays+=batches.arrays;
    ++thread_passes_[GetCurrentThreadId()];
    if(observed) alternate_.observe(item.key,frame,summary);
}
struct ParallelPasses::ParallelFrame {
    ParallelPasses* self;
    loop::Loop loop;
    int summary_mode;
    uint64_t frame;
    std::atomic<uint64_t> dwords{0},largest{0};
    DWORD main_thread=0;
    const uint32_t* order=nullptr; // dispatch order (queue indices), concurrent only
    std::atomic<size_t> finished{0};
};
void ParallelPasses::parallel_body(void* capture,void*) {
    auto& frame=*static_cast<ParallelFrame*>(capture);
    // Executors take the pool lock; workers also take frame memory from their
    // own arena while the main thread keeps the engine's chunk.
    const bool concurrent=frame.loop.order==loop::Order::concurrent;
    if(concurrent) PoolGuard::executor_begin(GetCurrentThreadId()!=frame.main_thread);
    loop::run_items(frame.loop,[&](size_t n) {
        const size_t i=frame.order?frame.order[n]:n;
        uint64_t dwords=0,largest=0;
        ProxyPasses::pass_begin(i);
        frame.self->record(frame.self->queue_[i],dwords,largest,frame.summary_mode,frame.frame);
        ProxyPasses::pass_end();
        frame.finished.fetch_add(1,std::memory_order_release);
        frame.self->join_finished_.fetch_add(1,std::memory_order_relaxed);
        // Parts of a running batch are on the join's critical path: take them
        // before the next (shorter, longest-first order) pass (§11.18).
        if(concurrent) while(PoolGuard::help_once()) {}
        frame.dwords+=dwords;
        for(auto seen=frame.largest.load();largest>seen && !frame.largest.compare_exchange_weak(seen,largest););
    });
    // §11.18: with no pass left, record parts of the passes still running.
    if(concurrent)
        for(unsigned idle=0;frame.finished.load(std::memory_order_acquire)<frame.loop.count;)
            if(PoolGuard::help_once()) idle=0;
            else if(++idle<64) YieldProcessor();
            else SwitchToThread();
    if(concurrent) PoolGuard::executor_end();
}
void ParallelPasses::join() noexcept {
    if(!latched_) return;
    latched_=false;
    const auto mode=frame_mode_;
    if(mode==Mode::off) {
        std::lock_guard stats(stats_mutex_);
        ++counters_.frames_off;
        return;
    }
    joining_=true;
    uint64_t frame_dwords=0,largest=0;
    const auto start=qpc_now();
    bool parallel=mode==Mode::parallel && queued_>1;
    if(parallel) {
        // A pass object recorded by two executors would consume its state twice (§2.11).
        pointers_.resize(queued_);
        for(size_t i=0;i<queued_;++i) pointers_[i]=queue_[i].pass;
        std::sort(pointers_.begin(),pointers_.end());
        if(std::adjacent_find(pointers_.begin(),pointers_.end())!=pointers_.end()) {
            parallel=false;
            std::lock_guard stats(stats_mutex_);
            ++counters_.duplicate_frames;
        }
    }
    if(parallel) {
        ParallelFrame frame{this,{},summary_mode_,frame_index_};
        frame.loop.count=queued_;frame.loop.order=frame_options_.order;frame.main_thread=GetCurrentThreadId();
        const auto executors=std::clamp<unsigned>(frame_options_.executors?frame_options_.executors:workers_+1,1,std::min(workers_+1,255u));
        if(frame.loop.order==loop::Order::concurrent) {
            expected_.resize(queued_);dispatch_.resize(queued_);
            {
                std::lock_guard stats(stats_mutex_);
                for(size_t i=0;i<queued_;++i) {
                    const auto found=keys_.find(queue_[i].key);
                    expected_[i]=found==keys_.end() || !found->second.passes?0:found->second.ticks/found->second.passes;
                }
            }
            loop::longest_first(expected_.data(),queued_,dispatch_.data());
            frame.order=dispatch_.data();
        }
        const bool proxy_frame=frame.loop.order==loop::Order::concurrent && proxy_.enabled();
        if(frame.loop.order==loop::Order::concurrent) PoolGuard::count_window();
        if(proxy_frame) proxy_.frame_begin(queued_,true);
        join_frame_.store(frame_index_);join_count_.store(queued_);join_finished_.store(0);
        const bool bounded=join_watch_.arm(join_stall_ms);
        loop::run_parallel_loop(task_table_,base_+loop_vtable_rva,static_cast<uint8_t>(executors),"ot_parallel_passes",&frame,&parallel_body);
        if(bounded && join_watch_.disarm())
            log("parallel_passes: the stalled join of frame "+std::to_string(frame_index_)+" ended after "+
                std::to_string((qpc_now()-start)*1000/qpc_frequency())+" ms");
        // multicore.md §5.2.3: the proxy gets the passes' cameras in queue order.
        if(proxy_frame) proxy_.frame_end();
        frame_dwords=frame.dwords.load();largest=frame.largest.load();
        std::lock_guard stats(stats_mutex_);
        counters_.wait_ticks+=frame.loop.wait_ticks.load();counters_.hold_ticks+=frame.loop.hold_ticks.load();
    } else {
        // With the proxy hooks in place, serial frames check the logged hand-over against the proxy (multicore.md §8 S2).
        const bool proxy_frame=proxy_.enabled();
        if(proxy_frame) proxy_.frame_begin(queued_,false);
        for(size_t i=0;i<queued_;++i) {
            ProxyPasses::pass_begin(i);
            record(queue_[i],frame_dwords,largest,summary_mode_,frame_index_);
            ProxyPasses::pass_end();
        }
        if(proxy_frame) proxy_.frame_end();
    }
    const auto ticks=qpc_now()-start;
    const bool overflowed=queued_==queue_.size();
    queued_=0;
    joining_=false;
    frame_active_.store(false);
    bool too_long=false,overflow_off=false,suspect=false;
    {
        std::lock_guard stats(stats_mutex_);
        ++(parallel?counters_.frames_parallel:counters_.frames_serial);
        if(parallel) counters_.parallel_join_ticks+=ticks;
        counters_.join.add(ticks);
        counters_.frame_dwords+=frame_dwords;counters_.frame_ticks+=ticks;counters_.largest_ticks+=largest;++counters_.frames_measured;
        suspect=alternate_.suspect();
        overflow_frames_=overflowed?overflow_frames_+1:0;
        const bool long_join=ticks>ms_ticks(join_limit_ms);
        counters_.long_joins+=long_join;
        long_frames_=long_join?long_frames_+1:0;
        too_long=long_frames_>=long_limit_frames;
        overflow_off=overflow_frames_>=overflow_limit_frames;
    }
    if(too_long) {long_frames_=0;turn_off("join exceeded 50 ms for 30 frames in a row");}
    if(suspect && !options_.report_only) turn_off("alternate: parallel frames differ from serial frames more than serial frames from each other");
    if(overflow_off) turn_off("deferral queue overflowed for 100 frames");
}
// A pool thread, once a join outlives join_stall_ms. The join cannot be cut
// short (a pass on another thread still writes its storage); the mode goes off
// so the next frames record in the engine's own order once this one ends.
void ParallelPasses::join_stalled(void* context) noexcept {
    auto& self=*static_cast<ParallelPasses*>(context);
    self.join_stalls_.fetch_add(1);
    try {
        self.turn_off("join of frame "+std::to_string(self.join_frame_.load())+" still running after "+std::to_string(join_stall_ms)+
            " ms ("+std::to_string(self.join_finished_.load())+" of "+std::to_string(self.join_count_.load())+
            " passes recorded); if the game stays frozen, a pass did not return (sample the threads with ot.cmd main_profile)");
    } catch(...) {self.requested_.store(0);}
}
json ParallelPasses::status() {
    json result={{"requested_mode",mode_name(requested_.load())},{"hooks_installed",static_cast<bool>(execute_hook_)},
        {"hooks_enabled",execute_hook_.enabled() && join_hook_.enabled()},{"frame_active",frame_active_.load()},
        {"game_folder_dxgi",game_folder_dxgi()},{"qpc_frequency",qpc_frequency()},{"non_main_calls",non_main_calls.load()}};
    std::lock_guard stats(stats_mutex_);
    const auto& c=counters_;
    result["frames"]={{"off",c.frames_off},{"serial",c.frames_serial},{"parallel",c.frames_parallel},{"duplicate_pointer_frames",c.duplicate_frames},{"long_joins",c.long_joins},
        {"stalled_joins",join_stalls_.load()},{"join_stall_ms",join_stall_ms}};
    const auto freq=static_cast<double>(qpc_frequency());
    json threads=json::object();
    for(const auto& [thread,count]:thread_passes_) threads[std::to_string(thread)]=count;
    result["parallel"]={{"order",loop::order_name(options_.order)},{"pool_guard",guard_.status()},{"proxy",proxy_.status()},{"executors_requested",options_.executors},{"workers",workers_},
        {"accept_foreign_hooks",options_.accept_foreign},{"turn_wait_ms",c.wait_ticks*1000.0/freq},{"pass_hold_ms",c.hold_ticks*1000.0/freq},
        {"join_ms",c.parallel_join_ticks*1000.0/freq},{"passes_by_thread",std::move(threads)}};
    const auto rates=[](const loop::Rates& r){return json{{"compared",r.compared},{"rate",r.rate()},{"structure_rate",r.rate(2)},
        {"level1_size",r.differ[1]},{"level2_tokens",r.differ[2]},{"level3_content",r.differ[3]}};};
    const auto named=[&](uint64_t key,json value) {
        const auto found=keys_.find(key);
        value["name"]=found!=keys_.end()?found->second.name:"";value["space"]=found!=keys_.end()?found->second.space:"";
        return value;
    };
    const auto difference=[&](const std::optional<loop::Alternate::Difference>& d)->json {
        if(!d) return nullptr;
        return named(d->key,{{"level",d->level},{"frame",d->frame},{"dwords",{d->now.dwords,d->before.dwords}},
            {"draws",{d->now.draws,d->before.draws}},{"stop_token",{d->now.stop_token,d->before.stop_token}}});
    };
    // Keys with the most structural cross differences, to tell a worker effect
    // (baseline 0) from a scene that changes every frame (baseline alike).
    auto key_rates=alternate_.key_rates();
    std::sort(key_rates.begin(),key_rates.end(),[](const auto& a,const auto& b){return a.cross_structure>b.cross_structure;});
    json structure_keys=json::array();
    for(size_t i=0;i<key_rates.size() && i<15 && key_rates[i].cross_structure;++i) {
        const auto& k=key_rates[i];
        structure_keys.push_back(named(k.key,{{"cross",{k.cross_structure,k.cross}},{"baseline",{k.baseline_structure,k.baseline}}}));
    }
    result["alternate"]={{"cross",rates(alternate_.cross())},{"baseline",rates(alternate_.baseline())},{"suspect",alternate_.suspect()},
        {"report_only",options_.report_only},{"first_cross_difference",difference(alternate_.first_cross())},
        {"first_structure_difference",difference(alternate_.first_structure_cross())},{"structure_keys",std::move(structure_keys)}};
    result["passes"]={{"deferred",c.deferred},{"marker_passthrough",c.marker},{"queue_overflow_or_bad_storage",c.overflow},
        {"orphaned_frames",c.orphaned},{"splice_used",c.splice_used},{"splice_fallback",c.splice_fallback},
        {"storage_records_at_deferral",{{"0",c.chunks[0]},{"1",c.chunks[1]},{"2",c.chunks[2]},{"3+",c.chunks[3]}}},
        {"front_dwords",{{"0",c.front[0]},{"4",c.front[1]},{"other",c.front[2]}}},
        {"back_dwords",{{"0",c.back[0]},{"4",c.back[1]},{"other",c.back[2]}}}};
    result["join"]=c.join.snapshot();
    if(c.frames_measured) result["joined_frame_mean"]={{"frames",c.frames_measured},
        {"dwords",c.frame_dwords/c.frames_measured},{"join_ticks",c.frame_ticks/c.frames_measured},
        {"largest_pass_ticks",c.largest_ticks/c.frames_measured}};
    std::vector<const KeyStats*> sorted;sorted.reserve(keys_.size());
    for(const auto& [key,entry]:keys_) sorted.push_back(&entry);
    std::sort(sorted.begin(),sorted.end(),[](auto* a,auto* b){return a->ticks>b->ticks;});
    json keys=json::array();
    for(size_t i=0;i<sorted.size() && i<60;++i) {
        const auto& k=*sorted[i];
        keys.push_back({{"name",k.name},{"space",k.space},{"passes",k.passes},{"ticks",k.ticks},{"max_ticks",k.max_ticks},
            {"dwords",k.dwords},{"raw_name_changes",k.raw_changes},
            {"batches",{{"calls",k.batch_calls},{"ticks",k.batch_ticks},{"items",k.batch_items},{"sorts",k.batch_sorts},{"arrays",k.batch_arrays}}}});
    }
    result["keys"]=std::move(keys);result["key_count"]=keys_.size();
    result["gate"]=gate_;
    result["off_reason"]=reason_.empty()?json(nullptr):json(reason_);
    result["error"]=error_.empty()?json(nullptr):json(error_);
    return result;
}
}
