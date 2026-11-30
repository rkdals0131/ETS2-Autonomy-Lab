#pragma once
#include <scssdk_telemetry.h>
#include <cstdint>
#include <cstddef>
#include "drive_api.hpp"

// What the resident loader offers a module besides the SDK bridge (loader 0.49.0 and newer).
// The loader owns it for the process lifetime; a module copies what it needs.
struct OtLoaderInfo {
    uint32_t abi;           // 1
    uint32_t size;          // sizeof(OtLoaderInfo); later fields are optional tails
    const char* version;    // the loader's own version
    uint32_t features;      // ot_loader_* bits
};
// The loader registered SCS_TELEMETRY_EVENT_gameplay at its SDK init and forwards each event to a
// module that subscribes through the bridge's register_for_event (telemetry 1.01).
inline constexpr uint32_t ot_loader_gameplay_events=1;

// C ABI only: no STL objects or ownership of allocations crosses this boundary.
struct OtModuleApi {
    uint32_t abi;
    uint32_t size;
    const char* version; // Valid until the module is released.
    scs_result_t (SCSAPIFUNC* initialize)(scs_u32_t,const scs_telemetry_init_params_t*);
    // Called by the resident loader on the SDK thread, outside module callbacks.
    // 1 means all callbacks/workers/hooks are drained and FreeLibrary is safe.
    // 0 retains the DLL and permits a later stop retry, never a replacement load.
    int (SCSAPIFUNC* stop)();
    // Optional ABI-1 tail: old loaders ignore it; old cores need only the prefix.
    void (SCSAPIFUNC* attach_drive)(const OtDriveHost*);
    // Optional ABI-1 tail (core 0.67.0): loader 0.49.0 and newer call it before attach_drive and
    // initialize. Older loaders never call it, so the module sees no loader features.
    void (SCSAPIFUNC* attach_loader)(const OtLoaderInfo*);
};
inline constexpr size_t ot_module_v1_prefix=offsetof(OtModuleApi,attach_drive);
// A loader calls a tail only when the module's size covers it: cores 0.42.0-0.66.0 end after
// attach_drive (40 bytes), so loader 0.49.0 still attaches their drive host.
inline constexpr size_t ot_module_attach_drive_end=offsetof(OtModuleApi,attach_drive)+sizeof(OtModuleApi::attach_drive);
inline constexpr size_t ot_module_attach_loader_end=offsetof(OtModuleApi,attach_loader)+sizeof(OtModuleApi::attach_loader);
static_assert(sizeof(void*)!=8 || (ot_module_attach_drive_end==40 && ot_module_attach_loader_end==48));
using OtGetModuleApi = const OtModuleApi* (SCSAPIFUNC*)(uint32_t abi);
