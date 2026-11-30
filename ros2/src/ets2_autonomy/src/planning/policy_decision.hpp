#pragma once
// The learned policy's decisions in the planner (docs/38, how the planner uses a policy; P3-5), without
// ROS or ONNX Runtime: the model is a function (planning/policy_model.hpp in the node, a stand-in
// in the tests). Every decision_ticks ticks (10 at the planner's 10 Hz: once a second), before the
// tree ticks, it observes, masks and runs the model; the wanted side is held in the Context
// (policy_side, policy_ready) until the next decision. After the tree's tick the decision's record
// is completed with the side the tree wanted in that tick and whether they agree.
//   shadow: the tree commands as without the policy; the agreement counts are kept.
//   command: the tree's Policy branch acts on policy_side (behavior.xml).
// Actions 3-6 are never applied here (docs/38: left open); with the action set "all" they are
// recorded, and want no side.
#include "planning/policy_io.hpp"
#include <cstdio>
#include <functional>
#include <optional>
#include <string>

namespace planning::policy {

// One run of the model: logits for the 7 actions, or why it failed.
struct ModelOutput {
    bool ok=false;
    std::array<float,ActionCount> logits{};
    std::string error;
};
using ModelFunction=std::function<ModelOutput(const float* obs,const float* mask)>;

struct DecisionRecord {
    double t=0;
    std::string mode;
    std::array<float,obs_size> obs{};
    std::array<float,ActionCount> mask{};
    ModelOutput output;
    int action=Keep;                  // argmax over the allowed actions (Keep when the run failed)
    int policy_side=0;                // the side the decision wants (-1, 0, 1)
    int tree_side=0;                  // the side the tree wanted in the same tick
    std::string tree_reason;          // the reason of the tree's wish ("" none)
    bool agree=false;
};

// The side the tree wanted in the tick just ended (Context::end's wish): -1, 0, 1. A wish the
// driver cancelled (the assistance's signal turned off) is none, as the state machine sees it.
inline int tree_side(const Context& c) {
    const bool wanted=c.want_side!=0 && !(c.want_reason!="driver" && c.w.signal_cancelled);
    return wanted?c.want_side:0;
}

class Decisions {
public:
    ActionSet action_set=ActionSet::Lane;
    int decision_ticks=10;            // decision_period_s at the planner's 10 Hz
    SettingLimits limits;

    // Before the tree's tick: on a decision tick, observe, mask, run the model and set the
    // Context's policy_side and policy_ready (a failed run: no side, not ready). True when a
    // decision was made in this tick.
    bool before_tick(Context& c,const ObservationExtras& extras,const ModelFunction& model) {
        const bool due=ticks_++%std::max(1,decision_ticks)==0;
        if(!due) return false;
        DecisionRecord r;
        r.t=c.w.t;r.mode=c.policy;
        observe(c.w,c,extras,r.obs.data());
        action_mask(c,extras,action_set,r.mask.data(),limits);
        try {
            r.output=model?model(r.obs.data(),r.mask.data()):ModelOutput{false,{},"no model"};
        } catch(const std::exception& e) {
            r.output={false,{},e.what()};
        }
        if(r.output.ok) {
            r.action=choose(r.output.logits.data(),r.mask.data());
            r.policy_side=action_side(r.action);
            error_.clear();
        } else {
            r.action=Keep;r.policy_side=0;
            error_=r.output.error.empty()?"the model failed":r.output.error;
        }
        c.policy_ready=r.output.ok;c.policy_side=r.policy_side;
        pending_=std::move(r);
        return true;
    }
    // After Context::end: the decision of this tick, if any, completed; the counts updated.
    std::optional<DecisionRecord> after_tick(const Context& c) {
        if(!pending_) return std::nullopt;
        auto r=std::move(*pending_);pending_.reset();
        r.tree_side=tree_side(c);
        r.tree_reason=r.tree_side!=0?c.want_reason:"";
        r.agree=r.output.ok && r.policy_side==r.tree_side;
        if(r.output.ok) {
            ++decisions;agreed+=r.agree?1:0;
            if(r.tree_side!=0) {++tree_wanted;tree_wanted_agreed+=r.agree?1:0;}
            if(r.policy_side!=0) ++policy_wanted;
        } else ++failed;
        last_action=r.action;last_ok=r.output.ok;
        return r;
    }
    // The status line's part: "policy shadow: keep, agree 45/50, tree wanted a side 3/5" or why
    // it is unavailable.
    std::string status(const std::string& mode) const {
        if(mode=="off") return "";
        std::string text="policy "+mode+": ";
        if(!last_ok && !error_.empty()) return text+"unavailable ("+error_+")";
        if(decisions==0) return text+"no decision yet";
        char counts[160];
        std::snprintf(counts,sizeof counts,"%s, agree %ld/%ld, tree wanted a side %ld/%ld, policy wanted a side %ld",
                      action_names[size_t(last_action)],agreed,decisions,tree_wanted_agreed,tree_wanted,policy_wanted);
        return text+counts;
    }
    const std::string& error() const {return error_;}

    // Running counts over the decisions the model made (failed runs apart).
    long decisions=0,agreed=0,tree_wanted=0,tree_wanted_agreed=0,policy_wanted=0,failed=0;
    int last_action=Keep;bool last_ok=false;
private:
    long ticks_=0;
    std::optional<DecisionRecord> pending_;
    std::string error_;
};

// One decision as one JSON object (the planner's /ets2/planning/policy, kept by recordings).
inline nlohmann::json record_json(const DecisionRecord& r,const Decisions& d) {
    nlohmann::json j;
    j["t"]=r.t;j["mode"]=r.mode;j["ok"]=r.output.ok;
    if(!r.output.ok) j["error"]=r.output.error;
    j["mask"]=r.mask;j["logits"]=r.output.logits;
    j["action"]=r.action;j["action_name"]=action_names[size_t(r.action)];
    j["policy_side"]=r.policy_side;j["tree_side"]=r.tree_side;j["tree_reason"]=r.tree_reason;j["agree"]=r.agree;
    j["counts"]={{"decisions",d.decisions},{"agree",d.agreed},{"tree_wanted",d.tree_wanted},{"tree_wanted_agree",d.tree_wanted_agreed},
                 {"policy_wanted",d.policy_wanted},{"failed",d.failed}};
    j["obs"]=r.obs;
    return j;
}

} // namespace planning::policy
