#pragma once
#include "planning/yard_planner.hpp"
#include <type_traits>

namespace planning::hybrid {
using yard_detail::kPi;
using yard_detail::wrap;

// rev_turn: the tractor's heading changes summed while reversing since the last forward move of at
// least reverse_turn_reset_m; fwd: the forward distance since the last reverse.
struct Node {control::RigState s;double front,front0;int dir;double g,f;int parent;double rev_turn,fwd;};
struct Key {
    std::uint64_t tractor_and_first;
    std::array<std::uint8_t,control::kMaxRigTrailers-1> following{};
    std::size_t hash(std::size_t count) const {
        auto value=tractor_and_first;
        for(std::size_t j=0;j<count;++j) value=value*257+following[j];
        return std::hash<std::uint64_t>{}(value);
    }
    bool operator==(const Key&) const=default;
};

inline std::uint64_t cell_key(const control::RigState& s,const YardGrid& grid,double cell,double yaw_bin,double hitch_bin) {
    const auto ix=std::uint64_t(std::int64_t(std::floor((s.x-grid.x0)/cell))+32768)&0xFFFF,iy=std::uint64_t(std::int64_t(std::floor((s.y-grid.y0)/cell))+32768)&0xFFFF;
    const auto it=std::uint64_t(std::int64_t(std::floor((wrap(s.yaw)+kPi)/yaw_bin)))&0xFF,ib=std::uint64_t(std::int64_t(std::floor((s.hitch+kPi)/hitch_bin)))&0xFF;
    return ((ix<<16|iy)<<8|it)<<8|ib;
}

inline Key bin(const control::RigState& s,const YardGrid& grid,const auto& p,int dir,std::size_t count) {
    Key key{cell_key(s,grid,p.cell_m,p.yaw_bin_rad,p.hitch_bin_rad)<<1|std::uint64_t(dir>0)};
    for(std::size_t j=0;j<count;++j)
        key.following[j]=std::uint8_t(int(std::floor((s.following_hitches[j]+kPi)/p.hitch_bin_rad))&0xFF);
    return key;
}

inline double distance_bound(const yard_detail::Guide2d& guide,double x,double y,double gx,double gy,double back=0) {
    const double e=std::hypot(x-gx,y-gy),h=guide.at(x,y);
    return h>=1e5?e+20:std::max(h-back,e);
}

struct Search {
    std::vector<Node> nodes;
    int goal_node=-1;

    template<class Settings,class Result>
    void run(const control::RigModel& m,const Settings& p,const YardWorld& world,const yard_detail::Bodies& body,
             bool trailer,double margin,const control::RigState& start,double start_front,int start_dir,bool forward_only,
             Result& out,const auto& elapsed,const auto& heur,const auto& done,const auto& visit,const auto& extra_cost) {
        constexpr bool parking=std::is_same_v<Settings,YardPlannerSettings>;
        const double amax=p.front_fraction*m.front_max();
        double hitch_lim=p.hitch_max_rad,reverse_hitch_lim=0,turn_max=0,reverse_rate=0,reset=0,reverse_weight=1,switch_cost=0;
        if constexpr(parking) {
            hitch_lim=std::max(hitch_lim,start.max_articulation(m)+5*kPi/180);
            reverse_hitch_lim=std::min(hitch_lim,p.reverse_hitch_limit_rad);
            turn_max=trailer?p.reverse_turn_max_park_rad:p.reverse_turn_max_couple_rad;
            reverse_rate=p.rate_reverse_per_m;reset=p.reverse_turn_reset_m;reverse_weight=p.w_reverse;switch_cost=p.w_switch;
        }
        nodes.reserve(parking?1<<16:1<<15);
        const auto count=parking && trailer?m.following_trailers.size():0;
        const auto hash=[count](const Key& k) {return k.hash(count);};
        std::unordered_map<Key,int,decltype(hash)> best(0,hash);
        if constexpr(parking) best.reserve(1<<17);
        const auto key=[&](const control::RigState& s,int d) {
            return bin(s,world.grid,p,d,count);
        };
        using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> open;
        nodes.push_back({start,start_front,start_front,start_dir,0,p.h_weight*heur(start),-1,0,0});
        open.push({nodes[0].f,0});
        const std::array<double,7> full{-1,-.66,-.33,0,.33,.66,1};
        const std::array<double,5> ramps{-1,-.5,0,.5,1};
        const int subs=int(std::lround(p.step_m/p.sub_m));
        std::vector<control::RigState> samples;
        std::vector<double> ends;
        while(!open.empty()) {
            const auto [f,i]=open.top();open.pop();
            if(f>nodes[std::size_t(i)].f+1e-9) continue;
            if(done(f)) break;
            if(++out.expansions>p.max_expansions) {out.why="expansion limit";break;}
            if((out.expansions&(parking?255:127))==0 && elapsed()>p.time_limit_s) {out.why="time limit";break;}
            const Node n=nodes[std::size_t(i)];
            if(visit(i,n)) break;
            for(const int d:{1,-1}) {
                if(d<0 && (forward_only || (trailer && n.s.max_articulation(m)>reverse_hitch_lim))) continue;
                const bool cusp=n.dir!=d;
                const double rate=(d>0?p.rate_forward_per_m:reverse_rate)*p.step_m;
                ends.clear();
                if(cusp) for(const double a:full) ends.push_back(a*amax);
                else for(const double a:ramps) {const double e=std::clamp(n.front+a*rate,-amax,amax);if(ends.empty() || std::abs(ends.back()-e)>1e-6) ends.push_back(e);}
                for(const double a1:ends) {
                    samples.clear();
                    const double a0=cusp?a1:n.front;
                    control::RigState s=n.s;bool ok=true;double hitch_cost=0,turn=n.rev_turn,extra=0;
                    for(int k=1;k<=subs;++k) {
                        const double a=a0+(a1-a0)*(k-.5)/subs,yaw=s.yaw;
                        control::rig_step(s,d,a,p.sub_m,m,trailer);
                        const double angle=parking?s.max_articulation(m):std::abs(s.hitch);
                        if(trailer && angle>(d<0?reverse_hitch_lim:hitch_lim)) {ok=false;break;}
                        if(d<0 && (turn+=std::abs(wrap(s.yaw-yaw)))>turn_max) {ok=false;break;}
                        hitch_cost+=angle*p.sub_m;
                        if(k%2==0 || k==subs) samples.push_back(s);
                        extra+=extra_cost(s);
                    }
                    if(!ok) continue;
                    const double g=n.g+p.step_m*(d<0?reverse_weight:1)+(cusp && n.dir!=0?switch_cost:0)+extra+p.w_steer*std::abs(a1)/amax*p.step_m
                                   +p.w_dsteer*std::abs(a1-n.front)/amax+p.w_hitch*hitch_cost;
                    const auto k=key(s,d);
                    const auto it=best.find(k);
                    if(it!=best.end() && nodes[std::size_t(it->second)].g<=g) continue;
                    if(!std::all_of(samples.begin(),samples.end(),[&](const auto& pose) {
                        return yard_detail::collision_free(pose,m,body,trailer,world,margin);
                    })) continue;
                    const double fwd=d>0?(n.dir>0?n.fwd:0)+p.step_m:0;
                    nodes.push_back({s,a1,a0,d,g,g+p.h_weight*heur(s),i,fwd>=reset?0:turn,fwd});
                    best[k]=int(nodes.size()-1);
                    open.push({nodes.back().f,int(nodes.size()-1)});
                }
            }
        }
        out.ms=elapsed()*1000;
        if(goal_node<0 && out.why.empty()) out.why="no path";
    }

    void rebuild(double step,double sub,const control::RigModel& m,bool trailer,const auto& append) const {
        const int subs=int(std::lround(step/sub));
        std::vector<int> chain;for(int k=goal_node;k>=0;k=nodes[std::size_t(k)].parent) chain.push_back(k);
        std::reverse(chain.begin(),chain.end());
        for(std::size_t c=1;c<chain.size();++c) {
            const auto& nd=nodes[std::size_t(chain[c])];control::RigState s=nodes[std::size_t(chain[c-1])].s;
            for(int k=1;k<=subs;++k) {const double a=nd.front0+(nd.front-nd.front0)*(k-.5)/subs;control::rig_step(s,nd.dir,a,sub,m,trailer);append(s,a,nd.dir);}
        }
    }
};
} // namespace planning::hybrid
