#pragma once
// The map provider's files whole in recordings (P1-10): the followed lane file, the lanes beside it, the
// route and the scene (map_lane_provider --follow writes follow-lane.json, .left.json, .right.json,
// .route.json, .scene.json; formats in docs/37 and the provider's README) as they were at every moment
// of a drive, so that a recording read later has the lane files drive_speed and the planner read then.
// Each file is looked at once per period (its modification time and size); a new version (another time
// or size, and content other than the last sent) is read and, when it is one JSON document, sent whole as
// one message. A file that went away (no lane on that side) is sent as gone, once. The provider replaces
// each file at once (a temporary file moved over it), so a read sees one version; on Windows the read
// shares delete access, so it never makes the provider's replace wait (the provider retries a replace
// that a reader blocks, 25 ms at a time). A read whose file changed meanwhile is dropped and done again
// at the next look. No ROS here: map_files_node.cpp sends each message as std_msgs/String on its
// latched topic.
//
// A message is one JSON object:
//   side     "main", "left", "right", "route" or "scene"
//   file     the file's name
//   exists   false: the file is gone (no content)
//   version  this file's versions sent since the node started (1, 2, ...)
//   mtime    the file's modification time, local, ISO 8601 with ms ("" when gone)
//   size     bytes
//   content  the file's JSON exactly as the provider wrote it (spliced in, not parsed and written
//            again: written to a file it is the original byte for byte); null when gone
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace map_files {

struct Source {std::string side,path;};

// path_file's sibling for a side: follow-lane.json -> follow-lane.left.json (the provider's and
// drive_speed's naming, lane_source.hpp); a name without an extension gets ".<side>.json".
inline std::string sibling(const std::string& path_file,const std::string& side) {
    const auto dot=path_file.rfind('.'),slash=path_file.find_last_of("/\\");
    if(dot==std::string::npos || (slash!=std::string::npos && dot<slash)) return path_file+"."+side+".json";
    return path_file.substr(0,dot)+"."+side+path_file.substr(dot);
}
// The files of one follow output: the lane and its sides, then the route and the scene when asked.
inline std::vector<Source> sources(const std::string& path_file,bool route=true,bool scene=true) {
    std::vector<Source> out{{"main",path_file},{"left",sibling(path_file,"left")},{"right",sibling(path_file,"right")}};
    if(route) out.push_back({"route",sibling(path_file,"route")});
    if(scene) out.push_back({"scene",sibling(path_file,"scene")});
    return out;
}

// The whole file, read with every share mode (Windows: the provider can replace it meanwhile).
inline bool read_shared(const std::string& path,std::string& out) {
    out.clear();
#ifdef _WIN32
    const HANDLE file=CreateFileW(std::filesystem::path(path).c_str(),GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE|FILE_SHARE_DELETE,nullptr,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,nullptr);
    if(file==INVALID_HANDLE_VALUE) return false;
    LARGE_INTEGER size{};
    bool ok=GetFileSizeEx(file,&size)!=0 && size.QuadPart>=0 && size.QuadPart<(1LL<<31);
    if(ok) {
        out.resize(size_t(size.QuadPart));
        size_t done=0;
        while(ok && done<out.size()) {
            DWORD got=0;
            ok=ReadFile(file,out.data()+done,DWORD(out.size()-done),&got,nullptr)!=0;
            if(ok && got==0) break;   // shorter than its size said
            done+=got;
        }
        out.resize(done);
    }
    CloseHandle(file);
    return ok;
#else
    std::ifstream in(path,std::ios::binary);
    if(!in) return false;
    std::ostringstream text;text<<in.rdbuf();out=text.str();
    return true;
#endif
}

inline std::string local_time(std::filesystem::file_time_type t) {
    const auto system=std::chrono::clock_cast<std::chrono::system_clock>(t);
    const auto c=std::chrono::system_clock::to_time_t(system);std::tm local{};
#ifdef _WIN32
    localtime_s(&local,&c);
#else
    localtime_r(&c,&local);
#endif
    const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(system.time_since_epoch()).count()%1000;
    std::ostringstream out;out<<std::put_time(&local,"%Y-%m-%dT%H:%M:%S")<<'.'<<std::setw(3)<<std::setfill('0')<<(ms<0?ms+1000:ms);
    return out.str();
}

// One file's versions.
class Watch {
public:
    explicit Watch(Source source):source_(std::move(source)) {}
    const Source& source() const {return source_;}
    // One look: the message to send, none when nothing new.
    std::optional<std::string> poll() {
        std::error_code error;
        const auto status=std::filesystem::status(source_.path,error);
        if(error || !std::filesystem::is_regular_file(status)) {
            // Gone (or never there): said once.
            if(said_ && !exists_) return std::nullopt;
            said_=true;exists_=false;content_.clear();time_={};size_=0;
            return message(false,"",0);
        }
        const auto time=std::filesystem::last_write_time(source_.path,error);
        if(error) return std::nullopt;
        const auto size=std::filesystem::file_size(source_.path,error);
        if(error) return std::nullopt;
        if(said_ && exists_ && time==time_ && size==size_) return std::nullopt;
        if(time==bad_time_ && size==bad_size_) return std::nullopt;   // a version already found unusable
        std::string text;
        if(!read_shared(source_.path,text)) return std::nullopt;
        // Changed while it was read: the next look reads the newer version.
        const auto after=std::filesystem::last_write_time(source_.path,error);
        if(error || after!=time || text.size()!=size) return std::nullopt;
        if(!nlohmann::json::accept(text)) {++invalid;bad_time_=time;bad_size_=size;return std::nullopt;}
        time_=time;size_=size;
        if(said_ && exists_ && text==content_) return std::nullopt;   // touched, same content
        said_=true;exists_=true;content_=std::move(text);
        return message(true,local_time(time),size);
    }
    size_t versions() const {return version_;}
    size_t invalid=0;   // versions that were not one JSON document (not sent)
private:
    std::string message(bool exists,const std::string& mtime,std::uintmax_t size) {
        ++version_;
        nlohmann::json head={{"side",source_.side},{"file",std::filesystem::path(source_.path).filename().string()},{"exists",exists},
                             {"version",version_},{"mtime",mtime},{"size",size}};
        auto text=head.dump();
        text.pop_back();   // the closing brace: the content follows as it is
        text+=",\"content\":";
        text+=exists?content_:std::string("null");
        text+='}';
        return text;
    }
    Source source_;
    bool said_=false,exists_=false;
    std::filesystem::file_time_type time_{},bad_time_{};std::uintmax_t size_=0,bad_size_=0;
    std::string content_;
    size_t version_=0;
};

} // namespace map_files
