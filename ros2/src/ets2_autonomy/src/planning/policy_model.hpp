#pragma once
// The learned policy's model file (docs/38, the model file) with ONNX Runtime's C++ API, CPU,
// one thread. load() reads the file and checks it against contract C2 before it is used: the
// metadata contract, contract_version and obs_size, the inputs obs [N, 118] and mask [N, 7] and
// the output logits [N, 7] (float32). It refuses a file that differs and says why; this is the
// model's contract check, nothing to do with the game's version. run() never throws: a failure
// comes back as ModelOutput::ok false with the reason (the planner then has no policy decision).
#include "planning/policy_decision.hpp"
#include <onnxruntime_cxx_api.h>
#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace planning::policy {

class Model {
public:
    // True when the file is a contract C2 model ready to run; else error() says why.
    bool load(const std::string& path) {
        session_.reset();error_.clear();metadata_.clear();
        try {
            if(path.empty()) return fail("no model file given (policy_model)");
            if(!std::filesystem::exists(path)) return fail("model file not found: "+path);
            if(!env_) env_=std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING,"ets2_policy");
            Ort::SessionOptions options;
            options.SetIntraOpNumThreads(1);options.SetInterOpNumThreads(1);
            options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
            auto session=std::make_unique<Ort::Session>(*env_,std::filesystem::path(path).c_str(),options);
            Ort::AllocatorWithDefaultOptions allocator;
            // Metadata.
            const auto meta=session->GetModelMetadata();
            const auto value=[&](const char* key)->std::optional<std::string> {
                auto v=meta.LookupCustomMetadataMapAllocated(key,allocator);
                if(!v) return std::nullopt;
                return std::string(v.get());
            };
            for(const char* key:{"contract","contract_version","obs_size","actions","action_set","decision_period_s"})
                if(auto v=value(key)) metadata_[key]=*v;
            const auto expect=[&](const char* key,const std::string& wanted)->bool {
                const auto found=metadata_.find(key);
                if(found==metadata_.end()) return fail(std::string("metadata ")+key+" missing (wanted "+wanted+")");
                if(found->second!=wanted) return fail(std::string("metadata ")+key+" is "+found->second+", wanted "+wanted);
                return true;
            };
            if(!expect("contract",contract) || !expect("contract_version",std::to_string(contract_version)) ||
               !expect("obs_size",std::to_string(obs_size))) return false;
            // Inputs and output: names, float32, last dimension.
            const auto check=[&](bool input,size_t index,const char* name,int64_t width)->bool {
                const auto got=input?session->GetInputNameAllocated(index,allocator):session->GetOutputNameAllocated(index,allocator);
                if(std::string(got.get())!=name) return fail(std::string(input?"input ":"output ")+std::to_string(index)+" is "+got.get()+", wanted "+name);
                const auto info=input?session->GetInputTypeInfo(index):session->GetOutputTypeInfo(index);
                const auto tensor=info.GetTensorTypeAndShapeInfo();
                if(tensor.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) return fail(std::string(name)+" is not float32");
                const auto shape=tensor.GetShape();
                if(shape.size()!=2 || (shape[1]>=0 && shape[1]!=width)) return fail(std::string(name)+" is not [N, "+std::to_string(width)+"]");
                return true;
            };
            if(session->GetInputCount()!=2) return fail("the model has "+std::to_string(session->GetInputCount())+" inputs, wanted obs and mask");
            if(session->GetOutputCount()<1) return fail("the model has no output");
            if(!check(true,0,"obs",obs_size) || !check(true,1,"mask",ActionCount) || !check(false,0,"logits",ActionCount)) return false;
            session_=std::move(session);
            return true;
        } catch(const std::exception& e) {
            session_.reset();
            return fail(std::string("cannot load the model: ")+e.what());
        }
    }
    bool ready() const {return session_!=nullptr;}
    const std::string& error() const {return error_;}
    // The metadata found (contract, contract_version, obs_size, actions, action_set, decision_period_s).
    const std::map<std::string,std::string>& metadata() const {return metadata_;}
    std::string action_set() const {const auto f=metadata_.find("action_set");return f==metadata_.end()?"":f->second;}

    // One observation (obs_size values) and mask (ActionCount): the logits, or why not.
    ModelOutput run(const float* obs,const float* mask) {
        ModelOutput out;
        if(!session_) {out.error=error_.empty()?"no model loaded":error_;return out;}
        try {
            const auto memory=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
            const std::array<int64_t,2> obs_shape{1,obs_size},mask_shape{1,ActionCount};
            std::array<Ort::Value,2> inputs{
                Ort::Value::CreateTensor<float>(memory,const_cast<float*>(obs),size_t(obs_size),obs_shape.data(),obs_shape.size()),
                Ort::Value::CreateTensor<float>(memory,const_cast<float*>(mask),size_t(ActionCount),mask_shape.data(),mask_shape.size())};
            const char* input_names[]={"obs","mask"};const char* output_names[]={"logits"};
            auto outputs=session_->Run(Ort::RunOptions{nullptr},input_names,inputs.data(),inputs.size(),output_names,1);
            if(outputs.size()!=1 || !outputs[0].IsTensor()) {out.error="the model returned no logits tensor";return out;}
            const auto info=outputs[0].GetTensorTypeAndShapeInfo();
            if(info.GetElementCount()!=size_t(ActionCount)) {out.error="logits have "+std::to_string(info.GetElementCount())+" values, wanted 7";return out;}
            const float* logits=outputs[0].GetTensorData<float>();
            for(int a=0;a<ActionCount;++a) {
                if(std::isnan(logits[a])) {out.error="logits not a number";return out;}
                out.logits[size_t(a)]=logits[a];
            }
            out.ok=true;
        } catch(const std::exception& e) {
            out.error=std::string("model run failed: ")+e.what();
        }
        return out;
    }
private:
    bool fail(std::string why) {error_=std::move(why);return false;}
    std::unique_ptr<Ort::Env> env_;
    std::unique_ptr<Ort::Session> session_;
    std::map<std::string,std::string> metadata_;
    std::string error_;
};

} // namespace planning::policy
