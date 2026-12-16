/// 검증 수준: 구성요소 시험
/// @covers uniform_slice.hpp
// Game-free check of the first uniform ring slice hook's patch (pool_guard.cpp,
// game 1.62.4.2 0x2EDB1E). There the hook patches test rcx,rcx; je rel8, so the
// relocated bytes hold a relative branch. Code of the same shape is hooked with
// the vendored SafetyHook: the patch must take exactly those 5 bytes, the
// trampoline must carry test rcx,rcx and a near je to the original target
// (uniform::relocated_test_je, which PoolGuard::install checks), and a mid hook
// that replaces rcx must decide the branch both ways, as slice_first does.
#include "uniform_slice.hpp"
#include <windows.h>
#include <safetyhook.hpp>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>

namespace {
int failures=0;
void check(bool ok,const char* what) {std::printf("%s %s\n",ok?"PASS":"FAIL",what);if(!ok) ++failures;}

// f(rcx): 1 on the fall-through, 2 at the je target. Offsets as at 0x2EDB17:
// the load (here mov rax,rcx), then the patched test/je.
constexpr std::array<uint8_t,20> code={
    0x48,0x89,0xC8,                // +0  mov rax,rcx
    0x48,0x85,0xC9,                // +3  test rcx,rcx   <- hook
    0x74,0x06,                     // +6  je +14
    0xB8,0x01,0x00,0x00,0x00,      // +8  mov eax,1
    0xC3,                          // +13 ret
    0xB8,0x02,0x00,0x00,0x00,      // +14 mov eax,2
    0xC3};                         // +19 ret
constexpr size_t site=3,je_target=14;
uintptr_t replacement=0;
void replace_rcx(safetyhook::Context& context) {context.rcx=replacement;}
}

int main() {
    auto* memory=static_cast<uint8_t*>(VirtualAlloc(nullptr,0x1000,MEM_COMMIT|MEM_RESERVE,PAGE_EXECUTE_READWRITE));
    if(!memory) {std::puts("FAIL VirtualAlloc");return 1;}
    std::memcpy(memory,code.data(),code.size());
    FlushInstructionCache(GetCurrentProcess(),memory,code.size());
    const auto f=reinterpret_cast<int(*)(uintptr_t)>(memory);
    check(f(0)==2 && f(5)==1,"the unhooked code branches on rcx");

    auto created=safetyhook::MidHook::create(memory+site,&replace_rcx,safetyhook::MidHook::StartDisabled);
    check(static_cast<bool>(created),"SafetyHook hooks test rcx,rcx; je rel8");
    if(!created) {std::puts("FAILED");return 1;}
    auto hook=std::move(*created);
    const auto& stolen=hook.original_bytes();
    const std::array<uint8_t,5> expected={0x48,0x85,0xC9,0x74,0x06};
    check(stolen.size()==expected.size() && std::equal(stolen.begin(),stolen.end(),expected.begin()),
          "the patch takes exactly test rcx,rcx and the je");
    const auto target=reinterpret_cast<uintptr_t>(memory+je_target);
    check(ot::uniform::relocated_test_je(hook.trampoline().data(),hook.trampoline().address(),target),
          "the trampoline holds test rcx,rcx and a near je to the original target");
    check(!ot::uniform::relocated_test_je(hook.trampoline().data(),hook.trampoline().address(),target+1),
          "the check refuses another target");
    const std::array<uint8_t,9> short_je={0x48,0x85,0xC9,0x74,0x06,0x90,0x90,0x90,0x90};
    check(!ot::uniform::relocated_test_je(short_je.data(),0x1000,0x100D),"the check refuses a short je");

    check(static_cast<bool>(hook.enable()),"the hook enables");
    replacement=0x1234;
    check(f(0)==1,"a non-null rcx from the hook falls through (the slice view is never null)");
    replacement=0;
    check(f(5)==2,"a null rcx from the hook takes the relocated je");
    check(static_cast<bool>(hook.disable()) && f(0)==2 && f(5)==1,"disabled, the code branches on its own rcx again");
    hook.reset();
    check(std::memcmp(memory,code.data(),code.size())==0,"reset restores the original bytes");
    VirtualFree(memory,0,MEM_RELEASE);
    std::printf(failures?"FAILED %d\n":"ALL PASSED\n",failures);
    return failures?1:0;
}
