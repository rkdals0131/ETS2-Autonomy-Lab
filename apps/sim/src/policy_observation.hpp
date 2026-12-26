#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <nlohmann/json.hpp>
#include <vector>

// 신경망 관측은 현재 시각의 정책 장면과 이미 제출한 예측만 읽는다.
// 차량 동역학, 실제 평가용 위치와 아직 도착하지 않은 다음 장면은 참조하지 않는다.
namespace policy_observation {
struct Observation {
    // traj.observation.SHAPES 순서. PolicyDriver와 같이 신호 종류와 유효 여부도 float32다.
    float ego_hist[5][10],prev_plan[16][5],prev_valid[16],rig_bodies[4][10];
    float map[96][10][11],map_attr[96][10],signals[24][12],signal_type[24];
    float agents[32][5][11],agent_attr[32][12],poses[157][3];
    float corridor[291][16],corridor_meta[7];
};
// Inputs of the longitudinal rules, outside the checkpoint ABI.
// Datasets keep the row width without them.
struct Cruise {
    float speeds[7];  // where the truck is after 0 to 6 s at its present speed, at least 3 m/s
    float road_limit,headway,request;  // request: the last answer's planned acceleration at this time
};
inline constexpr size_t observation_width=sizeof(Observation)/sizeof(float);
inline constexpr size_t driving_width=observation_width+sizeof(Cruise)/sizeof(float);
struct Details {
    int64_t ids[32];
    int64_t count;
    double measured_edge;
};

struct Frame {
    double t,x,y,yaw,stamp;
    std::array<double,6> ego;
    struct Agent {int64_t id; double x,y,yaw,speed,acceleration;};
    std::vector<Agent> objects;
};

class History {
    std::deque<Frame> frames_;
    Frame reference_{};
    std::vector<std::array<double,5>> plan_;
    std::vector<double> requests_;
    void set_plan(const nlohmann::json& scene,const nlohmann::json& path);
    bool follows(double time) const;
public:
    double previous_time() const {return frames_.empty()?-1.:frames_.back().t;}
    // accel: the answer's requested accelerations, 0.1 s apart from the scene's time.
    void remember(const nlohmann::json& scene,const nlohmann::json& path,const nlohmann::json& accel);
    void pack(const nlohmann::json& scene,Observation& out,Details& details,bool road_input=true,Cruise* cruise=nullptr) const;
    static void observe(const nlohmann::json& input,Observation& out,Details& details,Cruise* cruise=nullptr);
};
} // namespace policy_observation
