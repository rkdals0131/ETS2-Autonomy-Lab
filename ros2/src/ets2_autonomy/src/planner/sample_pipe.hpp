#pragma once
#include <string>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

class SamplePipe {
#ifdef _WIN32
    HANDLE pipe_=INVALID_HANDLE_VALUE;
    std::string buffer_;
#endif
    std::string name_;
public:
    SamplePipe() {
#ifdef _WIN32
        name_=R"(\\.\pipe\ets2-neural-)" + std::to_string(GetCurrentProcessId());
        buffer_.resize(128*1024);
        pipe_=CreateNamedPipeA(name_.c_str(),PIPE_ACCESS_INBOUND|FILE_FLAG_FIRST_PIPE_INSTANCE,
            PIPE_TYPE_MESSAGE|PIPE_READMODE_MESSAGE|PIPE_NOWAIT|PIPE_REJECT_REMOTE_CLIENTS,
            1,0,DWORD(buffer_.size()),0,nullptr);
        if(pipe_==INVALID_HANDLE_VALUE) name_.clear();
        else ConnectNamedPipe(pipe_,nullptr);
#endif
    }
    SamplePipe(const SamplePipe&)=delete;
    SamplePipe& operator=(const SamplePipe&)=delete;
    ~SamplePipe() {
#ifdef _WIN32
        if(pipe_!=INVALID_HANDLE_VALUE) CloseHandle(pipe_);
#endif
    }
    const std::string& name() const {return name_;}
    std::string take() {
#ifdef _WIN32
        if(pipe_==INVALID_HANDLE_VALUE) return {};
        DWORD n=0;
        if(PeekNamedPipe(pipe_,nullptr,0,nullptr,&n,nullptr)) {
            if(!n) return {};
            if(!ReadFile(pipe_,buffer_.data(),DWORD(buffer_.size()),&n,nullptr)) n=0;
        } else if(GetLastError()!=ERROR_BROKEN_PIPE) return {};
        DisconnectNamedPipe(pipe_);
        ConnectNamedPipe(pipe_,nullptr);
        return buffer_.substr(0,n);
#else
        return {};
#endif
    }
};
