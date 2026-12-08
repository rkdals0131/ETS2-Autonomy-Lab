#include "city/lane_source.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace city {

std::string ProviderLaneSource::snapshot_line(double x,double y,double z,double yaw) {
    const double heading=(yaw*180/std::numbers::pi-90)/360;
    char text[256];
    std::snprintf(text,sizeof text,R"({"sdk": {"truck.world.placement": {"value": {"position_m": [%.4f, %.4f, %.4f], "euler_rotations": [%.8f, 0, 0]}}}})",x,z,-y,heading);
    return text;
}

std::string LineProcess::quote(const std::string& arg) {
    std::string out="\"";
    for(const char c:arg) {if(c=='"') out+='\\';out+=c;}
    return out+"\"";
}

#ifdef _WIN32
namespace {
std::wstring widen(const std::string& s) {
    if(s.empty()) return {};
    const int n=MultiByteToWideChar(CP_UTF8,0,s.data(),int(s.size()),nullptr,0);
    std::wstring w(size_t(n),L'\0');
    MultiByteToWideChar(CP_UTF8,0,s.data(),int(s.size()),w.data(),n);
    return w;
}
} // namespace

struct LineProcess::Process {
    PROCESS_INFORMATION info{};
    HANDLE in_write=nullptr,out_read=nullptr,log=nullptr;
    std::string buffer;
    ~Process() {
        if(in_write) CloseHandle(in_write);
        if(info.hProcess) {
            if(WaitForSingleObject(info.hProcess,15000)!=WAIT_OBJECT_0) TerminateProcess(info.hProcess,1);
            CloseHandle(info.hProcess);CloseHandle(info.hThread);
        }
        if(out_read) CloseHandle(out_read);
        if(log && log!=INVALID_HANDLE_VALUE) CloseHandle(log);
    }
};

LineProcess::LineProcess(const std::string& command,const std::string& log_file):process_(std::make_unique<Process>()) {
    SECURITY_ATTRIBUTES sa{sizeof sa,nullptr,TRUE};
    HANDLE in_read=nullptr,out_write=nullptr;
    if(!CreatePipe(&in_read,&process_->in_write,&sa,0) || !CreatePipe(&process_->out_read,&out_write,&sa,0)) throw std::runtime_error("CreatePipe failed");
    SetHandleInformation(process_->in_write,HANDLE_FLAG_INHERIT,0);
    SetHandleInformation(process_->out_read,HANDLE_FLAG_INHERIT,0);
    process_->log=CreateFileW(widen(log_file).c_str(),GENERIC_WRITE,FILE_SHARE_READ,&sa,CREATE_ALWAYS,FILE_ATTRIBUTE_NORMAL,nullptr);
    STARTUPINFOW si{};si.cb=sizeof si;si.dwFlags=STARTF_USESTDHANDLES;
    si.hStdInput=in_read;si.hStdOutput=out_write;si.hStdError=process_->log!=INVALID_HANDLE_VALUE?process_->log:GetStdHandle(STD_ERROR_HANDLE);
    const auto wide=widen(command);
    std::vector<wchar_t> line(wide.begin(),wide.end());line.push_back(0);
    const BOOL ok=CreateProcessW(nullptr,line.data(),nullptr,nullptr,TRUE,CREATE_NO_WINDOW|BELOW_NORMAL_PRIORITY_CLASS,nullptr,nullptr,&si,&process_->info);
    CloseHandle(in_read);CloseHandle(out_write);
    if(!ok) throw std::runtime_error("Cannot start "+command+" (CreateProcess error "+std::to_string(GetLastError())+")");
}

LineProcess::LineProcess():process_(std::make_unique<Process>()) {}

LineProcess::~LineProcess()=default;

std::unique_ptr<LineProcess> LineProcess::connect(const std::string& name,double wait_s) {
    std::unique_ptr<LineProcess> line(new LineProcess());
    const auto path=widen("\\\\.\\pipe\\"+name);
    const auto until=std::chrono::steady_clock::now()+std::chrono::duration<double>(wait_s);
    for(;;) {
        const HANDLE pipe=CreateFileW(path.c_str(),GENERIC_READ|GENERIC_WRITE,0,nullptr,OPEN_EXISTING,0,nullptr);
        if(pipe!=INVALID_HANDLE_VALUE) {
            line->process_->in_write=pipe;
            if(!DuplicateHandle(GetCurrentProcess(),pipe,GetCurrentProcess(),&line->process_->out_read,0,FALSE,DUPLICATE_SAME_ACCESS))
                throw std::runtime_error("DuplicateHandle failed");
            return line;
        }
        const DWORD error=GetLastError();
        if(error!=ERROR_PIPE_BUSY && error!=ERROR_FILE_NOT_FOUND) throw std::runtime_error("Cannot open pipe "+name+" (error "+std::to_string(error)+")");
        if(std::chrono::steady_clock::now()>until) throw std::runtime_error("Nothing serves pipe "+name);
        if(error==ERROR_PIPE_BUSY) WaitNamedPipeW(path.c_str(),1000);
        else Sleep(50);
    }
}

void LineProcess::send(const std::string& line) {
    const auto text=line+"\n";
    DWORD written=0;
    if(!WriteFile(process_->in_write,text.data(),DWORD(text.size()),&written,nullptr)) throw std::runtime_error("The child process stopped reading (see its log)");
}

std::string LineProcess::ask(const std::string& line) {
    send(line);
    auto& buffer=process_->buffer;
    for(;;) {
        const auto newline=buffer.find('\n');
        if(newline!=std::string::npos) {
            auto answer=buffer.substr(0,newline);buffer.erase(0,newline+1);
            if(!answer.empty() && answer.back()=='\r') answer.pop_back();
            return answer;
        }
        char chunk[4096];DWORD got=0;
        if(!ReadFile(process_->out_read,chunk,sizeof chunk,&got,nullptr) || got==0) throw std::runtime_error("The child process stopped answering (see its log)");
        buffer.append(chunk,got);
    }
}

ProviderLaneSource::ProviderLaneSource(const Options& options):options_(options) {
    std::filesystem::create_directories(std::filesystem::path(options.out_file).parent_path());
    if(!options.pipe.empty()) {
        process_=LineProcess::connect(options.pipe,120);
        process_->send(nlohmann::json{{"out",options.out_file},{"route",options.route_file},
                                      {"log",options.log_file.empty()?options.out_file+".provider.log":options.log_file},
                                      {"distance_m",int(options.distance_m)},{"scene_radius_m",int(options.scene_radius_m)}}.dump());
        return;
    }
    std::string command=LineProcess::quote(options.dotnet)+" "+LineProcess::quote(options.dll)+" --game "+LineProcess::quote(options.game)+" --follow --snapshot - --out "+
                        LineProcess::quote(options.out_file)+" --distance-m "+std::to_string(int(options.distance_m))+" --scene-radius-m "+std::to_string(int(options.scene_radius_m));
    if(!options.route_file.empty()) command+=" --route "+LineProcess::quote(options.route_file);
    SetEnvironmentVariableW(L"DOTNET_CLI_TELEMETRY_OPTOUT",L"1");
    process_=std::make_unique<LineProcess>(command,options.log_file.empty()?options.out_file+".provider.log":options.log_file);
}

ProviderLaneSource::~ProviderLaneSource()=default;

std::string ProviderLaneSource::update(double x,double y,double z,double yaw) {
    return process_->ask(snapshot_line(x,y,z,yaw));
}
#else
struct LineProcess::Process {};
LineProcess::LineProcess(const std::string&,const std::string&) {throw std::runtime_error("Child processes are implemented for Windows only");}
LineProcess::LineProcess()=default;
LineProcess::~LineProcess()=default;
std::unique_ptr<LineProcess> LineProcess::connect(const std::string&,double) {throw std::runtime_error("Named pipes are implemented for Windows only");}
void LineProcess::send(const std::string&) {}
std::string LineProcess::ask(const std::string&) {return "";}
ProviderLaneSource::ProviderLaneSource(const Options& options):options_(options) {throw std::runtime_error("The provider process is implemented for Windows only");}
ProviderLaneSource::~ProviderLaneSource()=default;
std::string ProviderLaneSource::update(double,double,double,double) {return "";}
#endif

} // namespace city
