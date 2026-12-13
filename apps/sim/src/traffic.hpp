#pragma once
// Traffic on the synthetic road: cars and tractor-semitrailers, speed by IDM (Treiber), lane
// changes by MOBIL with a keep-right bias (European rule), in Frenet coordinates of the road.
// A semitrailer is one IDM vehicle seen as two boxes, the tractor and the trailer (towed_by the
// tractor), as the game's traffic ground truth delivers them (TrafficObject, control/lane_gap.hpp).
// The ego takes part as a vehicle the traffic reacts to (leader or follower), driven elsewhere.
// Traffic exists in a bubble around the ego (behind and ahead), refilled at its edges.
#include "control/lane_gap.hpp"
#include "road.hpp"
#include <cstdint>
#include <random>
#include <vector>

namespace sim {

struct IdmParams {double v0=30,T=1.5,s0=2,a=1.2,b=2;};

struct Agent {
    uint64_t id=0,trailer_id=0;   // a semi's trailer box has its own id
    bool semi=false,ego=false;
    double length=4.5,width=1.9;  // front bumper to the rearmost point (a semi: to the trailer's rear)
    double tractor_length=0,trailer_length=0,trailer_front=0; // semi: the trailer's front behind the front bumper
    double s=0;                   // front bumper, reference arc length
    double d=0,d_rear=0;          // lateral of the front and of the rear (the ego's trailer swings)
    double d_rate=0;              // m/s, during a lane change
    double v=0,a=0;
    int lane=0,target=-1;         // the lane and, during a lane change, the one it moves to
    double change_from=0,change_t=0,change_duration=4.5,cooldown=0,mobil_timer=0;
    IdmParams idm;
    double politeness=.3,threshold=.1,bias_right=.3;
    bool at_reset=false;          // the same vehicles in both arms of a paired rollout
};

// IDM acceleration of a vehicle at speed v behind a leader gap m ahead at speed v_lead (no leader:
// gap infinite). Bounded below by -9 m/s^2 (the tyres).
double idm_accel(const IdmParams& p,double v,double gap,double v_lead);

class Traffic {
public:
    struct Params {
        double density_per_km_lane=10;   // vehicles per km per lane in the bubble
        double truck_share=.35;
        // Desired speeds and sizes; the defaults follow the first drive's recording (README
        // "Traffic from the recording") on an 80 km/h road: cars 1.25-1.7 x the truck limit,
        // semis 0.88-1.03 x, vans (a share of the cars) a slower car with a longer box.
        double car_v0_kmh[2]{100,135},truck_v0_kmh[2]{70,82};
        double car_length[2]{4.0,5.0},tractor_length[2]{6.0,6.6},trailer_length[2]{11.3,13.8};
        double van_share=.2,van_length[2]{5.9,7.2},van_v0_scale=.8;
        double truck_time_gap_s[2]{1.8,2.4};   // the semis' IDM T
        double bubble_back_m=500,bubble_front_m=1200;
        bool spawn=true;                 // keep the density at the bubble's edges
        double b_safe=4,ego_b_safe=2;    // MOBIL safety: deceleration forced on the new follower
        int truck_max_lane=1;            // with 3+ lanes semis stay in the two rightmost
        double change_duration_s[2]{4,6};
        bool fit_followers=false;        // limit initial approach speeds behind the truck using IDM
        double headway_scale=1;          // IDM following time, after placing the initial traffic
    };
    void reset(const Road* road,const Params& params,uint64_t seed);
    // The immediate follower in a recorded start. Only its current state
    // is observed. IDM and MOBIL take over from the first step.
    struct Follower {double gap_m=-1,speed_mps=0,length_m=0;bool heavy=false;};
    void place_follower(const Agent& ego,const Follower& follower);
    // Initial traffic around the ego's place (keeps clear of its lane near it).
    void fill(const Agent& ego);
    // A vehicle at front bumper s in lane, speed v and desired speed v0 (tests and scenarios).
    Agent& add(int lane,double s,double v,double v0,bool semi,double length=0,double trailer_length=0);
    // Replace only this vehicle's free acceleration. Traffic can still make
    // it brake for a new leader or change lanes.
    void replay_lead(const Agent& lead,const std::vector<double>& future_mps);
    // One step: IDM for everyone, MOBIL when due, lane change motion, spawning and removal.
    // ego: this frame's ego (it is not moved here), or nullptr.
    // Additional braking this step from having the ego as the immediate
    // leader, compared with the next vehicle in the same traffic state.
    // Also integrate time below desired speed for the original traffic until
    // it leaves the simulated road section. Replacement spawns are excluded.
    struct Effects {double speed_loss_mps=0,peak_mps2=0,delay_s=0,vehicle_s=0;};
    Effects step(double dt,const Agent* ego);
    // The boxes in the game's traffic form, for vehicles with any part within [s0, s1]; frenet
    // receives each box's centre (s, d) when given.
    void objects(double s0,double s1,std::vector<TrafficObject>& out,std::vector<std::array<double,2>>* frenet=nullptr) const;
    std::vector<Agent> agents;
    long long lane_changes=0;
    const Params& params() const {return params_;}
    // The lanes a vehicle occupies (bit k: lane k), from its front's and rear's lateral position.
    uint32_t occupied(const Agent& a) const;
private:
    uint32_t considered(const Agent& a) const;
    void enter(Agent& a);
    void make_vehicle(Agent& a,bool semi,double length,double trailer_length,bool* van=nullptr);
    bool spawn_one(int lane,const Agent& ego);
    const Road* road_=nullptr;
    Params params_;
    std::mt19937_64 rng_;
    uint64_t next_id_=1;
    double spawn_timer_=0;
    uint64_t replay_id_=0;
    double replay_s_=0;
    std::vector<double> speeds_;
    std::vector<const Agent*> order_;   // everyone by front s, this step
};

} // namespace sim
