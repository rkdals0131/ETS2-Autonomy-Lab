#pragma once
// 녹화한 주변 차량. 각 차는 기록된 경로와 시각을 그대로 따른다.
// 트럭이나 그 때문에 늦어진 차가 앞을 막을 때만 같은 경로 위에서 속도를 줄인다.
// 깜빡이를 켜고 옮겨 갈 자리에 트럭이 있으면 트럭이 지나간 뒤에 들어간다.
// 늦어진 차는 기록된 정차 시간을 줄여 원래 시각으로 돌아온다. 신호는 다시 판단하지 않는다.
#include "city/box.hpp"
#include "control/lane_gap.hpp"
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace city {

class RecordedTraffic {
public:
    struct Truck {std::vector<Box> boxes;double v=0,z=0;};

    RecordedTraffic()=default;
    // python/bag_replay.py가 쓴 JSON. 시각 0은 주행의 시작이다.
    explicit RecordedTraffic(const std::string& file);

    explicit operator bool() const {return tracks_!=nullptr;}
    double duration() const {return duration_;}
    void start(const Truck& truck);
    // t에서 t+dt로 진행한다.
    void step(double t,double dt,const Truck& truck);
    const std::vector<TrafficObject>& objects() const {return objects_;}
    // 기록된 트럭이 이 자리에서 받은 제한 속도. 제한이 없던 곳은 NAN, 기록이 없으면 빈 값.
    std::optional<double> speed_limit_mps() const;

    size_t vehicles=0;          // 기록에 있는 차량과 피견인차
    std::set<uint64_t> delayed; // 기록보다 늦어진 적이 있는 연결 차량
    double max_delay_s=0;
    int dropped=0;              // 나타나는 자리에 트럭이 있어 제외한 차량
private:
    struct Sample {double t,x,y,z,yaw,v,a;uint8_t blinker;};
    struct Limit {double x,y,yaw,mps;};
    // 끊김 없는 관측 한 구간. group은 연결 차량의 맨 앞 차 번호다.
    struct Track {uint64_t id,group,towed_by;bool parked;double length,width,height;std::vector<Sample> samples;};
    struct Progress {double delay=0,v=0,a=0;};
    struct Obstacle {Box box;double v;};

    static Sample at(const Track& track,double t);
    double delay(uint64_t group) const;
    std::vector<Obstacle> obstacles(const Track& track,const Sample& now,const Truck& truck,bool late) const;
    bool meets(const Track& track,const Sample& now,double t,const std::vector<Obstacle>& obstacles) const;
    double safe_speed(const Track& track,const Sample& now,double t,const std::vector<Obstacle>& obstacles) const;
    double give_way(const Track& track,double t,double v,const Truck& truck) const;
    void advance(const Track& track,double t,double dt,const Truck& truck);
    void place(double t,const Truck& truck);
    void pass_limits(const Truck& truck);

    std::shared_ptr<const std::vector<Track>> tracks_;
    std::vector<Limit> limits_;
    size_t limits_passed_=0;
    double duration_=0;
    std::map<uint64_t,Progress> late_;
    std::vector<char> shown_,hidden_;   // tracks_와 같은 순서
    std::vector<size_t> active_;        // objects_와 같은 순서의 tracks_ 번호
    std::vector<TrafficObject> objects_;
};

} // namespace city
