#pragma once
// The road MPPI's per-scene preparation on the CPU (apps/learn/mppi/road.py and planner.py tracker_seed), in the
// scene's ego frame (x forward from the drive axle, y left): lane chunks and their successors, lane points every
// station, object hypotheses along the lane centre lines, per-station lanes and reference speed, and the
// branches' tracker seeds. The operations run in numpy's order, so results equal the Python path's up to the
// rounding of the C library's transcendental functions.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace planning::mppi_world {

using Pt=std::array<double,2>;
inline constexpr double kPi=std::numbers::pi;
inline constexpr double kNaN=std::numeric_limits<double>::quiet_NaN();
inline constexpr double kInf=std::numeric_limits<double>::infinity();

struct Params {
    double station_m=1.0;
    double lane_join_m=0.5;
    double lane_turn_rad=60.0*(kPi/180.0);
    double lane_match_m=2.0;
    double lane_heading_cos=std::cos(30.0*(kPi/180.0));
    int branches=3;
    double speed_cap_mps=14.0;
    double obj_default_length_m=4.6,obj_default_width_m=1.9;
    double same_heading_cos=std::cos(35.0*(kPi/180.0));
    double same_offset_m=14.0;
    double adj_band_lo=0.6,adj_band_hi=1.5;
    int follow_depth=3;
    double follow_max_m=35.0;
    double junction_room_m=3.0;
    double lane_width_default_m=3.5;
    double lat_accel_max=1.5;
    double preview_decel=1.0;
};
inline constexpr int kParamCount=20;

inline Params params_from(const double* v) {
    Params p;
    p.station_m=v[0];p.lane_join_m=v[1];p.lane_turn_rad=v[2];p.lane_match_m=v[3];p.lane_heading_cos=v[4];
    p.branches=int(v[5]);p.speed_cap_mps=v[6];p.obj_default_length_m=v[7];p.obj_default_width_m=v[8];
    p.same_heading_cos=v[9];p.same_offset_m=v[10];p.adj_band_lo=v[11];p.adj_band_hi=v[12];p.follow_depth=int(v[13]);
    p.follow_max_m=v[14];p.junction_room_m=v[15];p.lane_width_default_m=v[16];p.lat_accel_max=v[17];p.preview_decel=v[18];
    return p;
}
inline void params_to(const Params& p,double* v) {
    const double a[kParamCount]={p.station_m,p.lane_join_m,p.lane_turn_rad,p.lane_match_m,p.lane_heading_cos,double(p.branches),
                                 p.speed_cap_mps,p.obj_default_length_m,p.obj_default_width_m,p.same_heading_cos,p.same_offset_m,
                                 p.adj_band_lo,p.adj_band_hi,double(p.follow_depth),p.follow_max_m,p.junction_room_m,
                                 p.lane_width_default_m,p.lat_accel_max,p.preview_decel,0.0};
    std::copy(a,a+kParamCount,v);
}

// numpy's float remainder (np.mod): the sign of the divisor.
inline double py_mod(double a,double b) {
    double m=std::fmod(a,b);
    if(m!=0.0) {if((b<0)!=(m<0)) m+=b;}
    else m=std::copysign(0.0,b);
    return m;
}
inline double wrap(double a) {return kPi-py_mod(kPi-a,2*kPi);}
inline double norm2(double dx,double dy) {return std::sqrt(dx*dx+dy*dy);}
inline long round_index(double x,long n) {return std::clamp(long(std::nearbyint(x)),0L,n-1);}

// ---- Lanes ------------------------------------------------------------------------------------------
struct LaneInfo {double width_m=3.5;bool on_route=false,junction=false;};

struct Lanes {
    std::vector<std::vector<Pt>> chunks;        // the lanes with two points or more, as given
    std::vector<LaneInfo> chunk_info;
    std::vector<std::vector<int>> succ;         // per chunk: chunks starting at its end, straightest first
    std::vector<int> dense_lane;                // the lanes with two distinct points or more
    std::vector<int> dense_chunk;               // and each one's chunk
    std::vector<int> chunk_dense;               // per chunk: its index in dense_lane, -1 under two distinct points
    std::vector<std::vector<Pt>> dense_xy;      // their points every station_m, the last point included
    std::vector<std::vector<double>> dense_h;   // and the heading at each
};

inline std::vector<Pt> polyline(const std::vector<Pt>& pts) {
    if(pts.size()<2) return {{0.0,0.0},{1.0,0.0}};
    std::vector<Pt> out{pts[0]};
    for(std::size_t k=1;k<pts.size();++k)
        if(std::hypot(pts[k][0]-pts[k-1][0],pts[k][1]-pts[k-1][1])>1e-6) out.push_back(pts[k]);
    return out;
}

inline void densify(const std::vector<Pt>& line,double step,std::vector<Pt>& xy,std::vector<double>& h) {
    const std::size_t m=line.size()-1;
    std::vector<Pt> seg(m);
    std::vector<double> n(m),cum(m+1,0.0);
    for(std::size_t i=0;i<m;++i) {
        seg[i]={line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]};
        n[i]=std::hypot(seg[i][0],seg[i][1]);
        cum[i+1]=cum[i]+n[i];
    }
    const double total=cum[m];
    const long count=std::max(0L,long(std::ceil(total/step)));
    xy.clear();h.clear();
    xy.reserve(std::size_t(count)+1);h.reserve(std::size_t(count)+1);
    for(long q=0;q<=count;++q) {
        const double s=q<count?double(q)*step:total;
        const long i=std::clamp(long(std::upper_bound(cum.begin(),cum.end(),s)-cum.begin())-1,0L,long(m)-1);
        const double u=(s-cum[i])/n[i];
        xy.push_back({line[i][0]+u*seg[i][0],line[i][1]+u*seg[i][1]});
        h.push_back(std::atan2(seg[i][1],seg[i][0]));
    }
}

inline Lanes build_lanes(const std::vector<std::vector<Pt>>& lanes,const Params& p,const std::vector<LaneInfo>& info={}) {
    Lanes out;
    for(std::size_t i=0;i<lanes.size();++i) {
        if(lanes[i].size()<2) continue;
        out.chunks.push_back(lanes[i]);
        out.chunk_info.push_back(info.empty()?LaneInfo{p.lane_width_default_m}:info[i]);
        const auto line=polyline(lanes[i]);
        if(line.size()<2) {out.chunk_dense.push_back(-1);continue;}
        out.chunk_dense.push_back(int(out.dense_lane.size()));
        out.dense_chunk.push_back(int(out.chunks.size())-1);
        out.dense_lane.push_back(int(i));
        out.dense_xy.emplace_back();
        out.dense_h.emplace_back();
        densify(line,p.station_m,out.dense_xy.back(),out.dense_h.back());
    }
    const std::size_t c=out.chunks.size();
    out.succ.assign(c,{});
    std::vector<double> h_in(c),h_out(c);
    for(std::size_t i=0;i<c;++i) {
        const auto& k=out.chunks[i];
        h_in[i]=std::atan2(k[1][1]-k[0][1],k[1][0]-k[0][0]);
        const std::size_t e=k.size()-1;
        h_out[i]=std::atan2(k[e][1]-k[e-1][1],k[e][0]-k[e-1][0]);
    }
    std::vector<std::pair<double,int>> cand;
    for(std::size_t i=0;i<c;++i) {
        cand.clear();
        const Pt last=out.chunks[i].back();
        for(std::size_t j=0;j<c;++j) {
            if(i==j) continue;
            const Pt first=out.chunks[j].front();
            const double gap=norm2(last[0]-first[0],last[1]-first[1]);
            const double turn=std::abs(wrap(h_in[j]-h_out[i]));
            if(gap<p.lane_join_m && turn<p.lane_turn_rad) cand.emplace_back(turn,int(j));
        }
        std::stable_sort(cand.begin(),cand.end(),[](const auto& a,const auto& b) {return a.first<b.first;});
        for(const auto& [t,j]:cand) out.succ[i].push_back(j);
    }
    return out;
}

// ---- Path frame stations ------------------------------------------------------------------------------
// The route line resampled every station_m from behind_m behind the drive axle's projection to ahead_m before
// it, straight on past the line's ends: points xy, headings h, s from the projection; length_given: the line's
// reach past the projection.
struct PathStations {std::vector<Pt> xy;std::vector<double> h,s;double length_given=0;};

inline PathStations path_stations(const std::vector<Pt>& route,double behind_m,double ahead_m,double station_m) {
    const auto line=polyline(route);
    const std::size_t m=line.size()-1;
    std::vector<Pt> seg(m);
    std::vector<double> seg_h(m),l2(m),cum(m+1,0.0),cum_p(m+1,0.0);
    for(std::size_t i=0;i<m;++i) {
        seg[i]={line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]};
        seg_h[i]=std::atan2(seg[i][1],seg[i][0]);
        l2[i]=seg[i][0]*seg[i][0]+seg[i][1]*seg[i][1];
        cum[i+1]=cum[i]+std::hypot(seg[i][0],seg[i][1]);
        cum_p[i+1]=cum_p[i]+std::sqrt(l2[i]);
    }
    // Choose the nearest finite segment. Extend a terminal tangent only after selecting it.
    std::size_t best=0;
    double best_d=kInf,best_u=0;
    for(std::size_t i=0;i<m;++i) {
        const double r0=0.0-line[i][0],r1=0.0-line[i][1];
        double u=(r0*seg[i][0]+r1*seg[i][1])/l2[i];
        const double v=std::clamp(u,0.0,1.0);
        const double d=std::hypot(0.0-(line[i][0]+v*seg[i][0]),0.0-(line[i][1]+v*seg[i][1]));
        u=std::min(std::max(u,i==0?-kInf:0.0),i==m-1?kInf:1.0);
        if(d<best_d) {best_d=d;best=i;best_u=u;}
    }
    const double s0=cum_p[best]+best_u*std::sqrt(l2[best]);
    const double start=s0-behind_m,stop=s0+ahead_m+1e-9;
    const long count=std::max(0L,long(std::ceil((stop-start)/station_m)));
    PathStations out;
    out.xy.resize(std::size_t(count));
    out.h.resize(std::size_t(count));
    out.s.resize(std::size_t(count));
    const double delta=(start+station_m)-start;
    const double total=cum[m];
    const double cf=std::cos(seg_h[0]),sf=std::sin(seg_h[0]),cl=std::cos(seg_h[m-1]),sl=std::sin(seg_h[m-1]);
    for(long q=0;q<count;++q) {
        const double ss=q==0?start:q==1?start+station_m:start+double(q)*delta;
        const std::size_t k=std::size_t(q);
        if(ss<=0) {
            out.xy[k]={line[0][0]+ss*cf,line[0][1]+ss*sf};
            out.h[k]=seg_h[0];
        } else if(ss>=total) {
            out.xy[k]={line[m][0]+(ss-total)*cl,line[m][1]+(ss-total)*sl};
            out.h[k]=seg_h[m-1];
        } else {
            const std::size_t i=std::size_t(std::upper_bound(cum.begin(),cum.end(),ss)-cum.begin())-1;
            const double u=(ss-cum[i])/(cum[i+1]-cum[i]);
            out.xy[k]={line[i][0]+u*seg[i][0],line[i][1]+u*seg[i][1]};
            out.h[k]=seg_h[i];
        }
        out.s[k]=ss-s0;
    }
    out.length_given=total-s0;
    return out;
}

// ---- Object hypotheses (apps/learn/traj/scorer.py) ------------------------------------------------------
// Distance at the times with the speed v and acceleration a held, the speed within 0 and max(v, cap).
inline std::vector<double> travel(double v,double a,const std::vector<double>& t,double cap_mps) {
    v=std::max(v,0.0);
    std::vector<double> out(t.size());
    if(a<0) {
        const double ts=v/-a;
        for(std::size_t i=0;i<t.size();++i) out[i]=t[i]<ts?v*t[i]+0.5*a*t[i]*t[i]:0.5*v*ts;
        return out;
    }
    const double cap=v>=cap_mps?v:cap_mps;
    if(a<=0 || v>=cap) {
        for(std::size_t i=0;i<t.size();++i) out[i]=v*t[i];
        return out;
    }
    const double tc=(cap-v)/a;
    const double at_cap=v*tc+0.5*a*tc*tc;
    for(std::size_t i=0;i<t.size();++i) out[i]=t[i]<tc?v*t[i]+0.5*a*t[i]*t[i]:at_cap+cap*(t[i]-tc);
    return out;
}

struct Match {int chunk=-1,index=0;Pt q{};double lat=0;};

// The lane segment nearest the point within lane_match_m and heading within the lane heading, the point not past
// the chunk's ends by more than lane_join_m, or none. While
// the point is within keep_half of chunk keep_chunk (the lane matched before) heading along it, the match
// stays on that chunk.
inline Match match(const std::vector<std::vector<Pt>>& chunks,double x,double y,double yaw,const Params& p,int keep_chunk=-1,
                   double keep_half=0) {
    Match best,kept;
    double best_d=kInf,kept_d=kInf;
    for(std::size_t c=0;c<chunks.size();++c) {
        const auto& k=chunks[c];
        for(std::size_t i=0;i+1<k.size();++i) {
            const double a0=k[i][0],a1=k[i][1],b0=k[i+1][0]-a0,b1=k[i+1][1]-a1;
            const double seg=b0*b0+b1*b1;
            const double t=((x-a0)*b0+(y-a1)*b1)/std::max(seg,1e-9);
            const double u=std::clamp(t,0.0,1.0);
            const double d=std::hypot(a0+u*b0-x,a1+u*b1-y);
            const bool past=(i==0 && -t*std::sqrt(seg)>p.lane_join_m) || (i+2==k.size() && (t-1.0)*std::sqrt(seg)>p.lane_join_m);
            const bool heads=std::cos(std::atan2(b1,b0)-yaw)>=p.lane_heading_cos && seg>1e-9 && !past;
            const auto take=[&](Match& m,double& md) {
                md=d;
                m.chunk=int(c);m.index=int(i);
                m.q={a0+u*b0,a1+u*b1};
                m.lat=(b0*(y-a1)-b1*(x-a0))/std::sqrt(seg);
            };
            if(heads && d<=p.lane_match_m && d<best_d) take(best,best_d);
            if(heads && int(c)==keep_chunk && d<=keep_half && d<kept_d) take(kept,kept_d);
        }
    }
    return kept.chunk>=0?kept:best;
}

// Use a nearby road's curvature as a proxy for an unmapped opposing lane. Junction curves are directional.
inline Match match_reversed(const Lanes& lanes,double x,double y,double yaw,const Params& p) {
    Match best;
    double best_d=kInf,best_cos=0;
    bool past=false;
    for(std::size_t c=0;c<lanes.chunks.size();++c) {
        const auto& k=lanes.chunks[c];
        for(std::size_t i=0;i+1<k.size();++i) {
            const double a0=k[i][0],a1=k[i][1],b0=k[i+1][0]-a0,b1=k[i+1][1]-a1;
            const double seg=b0*b0+b1*b1;
            if(!(seg>1e-9)) continue;
            const double t=((x-a0)*b0+(y-a1)*b1)/seg;
            const double u=std::clamp(t,0.0,1.0);
            const double d=std::hypot(a0+u*b0-x,a1+u*b1-y);
            if(d<best_d) {
                best_d=d;best_cos=std::cos(std::atan2(b1,b0)-yaw);
                past=(i==0 && -t*std::sqrt(seg)>p.lane_join_m) || (i+2==k.size() && (t-1)*std::sqrt(seg)>p.lane_join_m);
                best.chunk=int(c);best.index=int(k.size()-2-i);
                best.q={a0+u*b0,a1+u*b1};
                best.lat=-(b0*(y-a1)-b1*(x-a0))/std::sqrt(seg);
            }
        }
    }
    if(best.chunk<0 || past || best_cos>-p.lane_heading_cos) return {};
    const auto& info=lanes.chunk_info[std::size_t(best.chunk)];
    if(info.junction || best_d>1.5*info.width_m) return {};
    return best;
}

// The road chunks run the other way in the same order. The reversed graph has no junction successors.
inline Lanes reversed(const Lanes& l,const Params& p) {
    auto chunks=l.chunks;
    for(auto& c:chunks) std::reverse(c.begin(),c.end());
    auto out=build_lanes(chunks,p,l.chunk_info);
    for(auto& next:out.succ) std::erase_if(next,[&](int j) {return l.chunk_info[std::size_t(j)].junction;});
    return out;
}

inline double path_length(const std::vector<Pt>& pts,std::size_t from) {
    double s=0;
    for(std::size_t i=from+1;i<pts.size();++i) s+=norm2(pts[i][0]-pts[i-1][0],pts[i][1]-pts[i-1][1]);
    return s;
}

// Centre lines from the matched projection on, one per branch at a fork (up to p.branches), each until it is
// need metres long or its chunks end; none of no length (the projection at a lane's end).
inline std::vector<std::vector<Pt>> branch_lines(const Lanes& l,const Match& m,double need,const Params& p) {
    struct Item {std::vector<Pt> pts;int c;double length;std::vector<int> seen;};
    std::vector<Pt> head{m.q};
    const auto& c0=l.chunks[std::size_t(m.chunk)];
    head.insert(head.end(),c0.begin()+m.index+1,c0.end());
    std::vector<std::vector<Pt>> out;
    std::vector<Item> stack;
    const double len0=path_length(head,0);
    stack.push_back({std::move(head),m.chunk,len0,{m.chunk}});
    while(!stack.empty() && int(out.size())<p.branches) {
        Item it=std::move(stack.back());
        stack.pop_back();
        std::vector<int> nxt;
        if(it.length<need)
            for(int j:l.succ[std::size_t(it.c)])
                if(std::find(it.seen.begin(),it.seen.end(),j)==it.seen.end()) nxt.push_back(j);
        if(nxt.empty()) {
            if(it.length>1e-9) out.push_back(std::move(it.pts));
            continue;
        }
        for(auto j=nxt.rbegin();j!=nxt.rend();++j) {
            const auto& more=l.chunks[std::size_t(*j)];
            std::vector<Pt> pts=it.pts;
            const std::size_t join=pts.size()-1;
            pts.insert(pts.end(),more.begin()+1,more.end());
            const double step=path_length(pts,join);
            auto seen=it.seen;
            seen.push_back(*j);
            stack.push_back({std::move(pts),*j,it.length+step,std::move(seen)});
        }
    }
    return out;
}

// Points and headings at arc lengths s on a polyline, straight on past its end.
inline void along(const std::vector<Pt>& line,const std::vector<double>& s,std::vector<Pt>& xy,std::vector<double>& h) {
    std::vector<Pt> pts{line[0]},seg;
    std::vector<double> n,cum{0.0};
    for(std::size_t i=0;i+1<line.size();++i) {
        const Pt d{line[i+1][0]-line[i][0],line[i+1][1]-line[i][1]};
        const double len=norm2(d[0],d[1]);
        if(!(len>1e-9)) continue;
        pts.push_back(line[i+1]);
        seg.push_back(d);
        n.push_back(len);
        cum.push_back(cum.back()+len);
    }
    xy.resize(s.size());
    h.resize(s.size());
    if(seg.empty()) {
        std::fill(xy.begin(),xy.end(),line[0]);
        std::fill(h.begin(),h.end(),0.0);
        return;
    }
    const long m=long(seg.size());
    for(std::size_t q=0;q<s.size();++q) {
        const long k=std::clamp(long(std::upper_bound(cum.begin(),cum.end(),s[q])-cum.begin())-1,0L,m-1);
        const double u=(s[q]-cum[k])/n[k];
        xy[q]={pts[k][0]+u*seg[k][0],pts[k][1]+u*seg[k][1]};
        h[q]=std::atan2(seg[k][1],seg[k][0]);
    }
}

// keep_chunk, keep_half: the lane matched before (match), keep_chunk -1 none.
struct Object {double x=0,y=0,yaw=0,v=0,length=0,width=0,a=0;int keep_chunk=-1;double keep_half=0;};
struct Hypotheses {
    std::vector<Pt> cen;          // [H * T]
    std::vector<double> yaw;      // [H * T]
    std::vector<Pt> half;         // [H] along, across
    std::vector<std::int64_t> owner;
    std::vector<double> speed;
    std::vector<std::int64_t> match_chunk;   // per object: the chunk of its match along a lane, -1 none
    std::vector<Pt> match_q;                 // and its projection there
    std::size_t count() const {return half.size();}
};

inline Hypotheses predict_objects(const Lanes& l,const std::vector<Object>& objects,const std::vector<double>& times,const Params& p) {
    Hypotheses out;
    std::vector<Pt> xy;
    std::vector<double> hh;
    std::optional<Lanes> back;
    for(std::size_t o=0;o<objects.size();++o) {
        const auto& r=objects[o];
        const double length=r.length>0.1?r.length:p.obj_default_length_m;
        const double width=r.width>0.1?r.width:p.obj_default_width_m;
        const auto s=travel(r.v,r.a,times,p.speed_cap_mps);
        Match start;
        const Lanes* on=&l;
        if(!l.chunks.empty()) start=match(l.chunks,r.x,r.y,r.yaw,p,r.keep_chunk,r.keep_half);
        out.match_chunk.push_back(start.chunk);
        out.match_q.push_back(start.q);
        if(start.chunk<0 && !l.chunks.empty()) {
            start=match_reversed(l,r.x,r.y,r.yaw,p);
            if(start.chunk>=0) {
                if(!back) back=reversed(l,p);
                on=&*back;
            }
        }
        std::vector<std::vector<Pt>> lines;
        if(start.chunk>=0) lines=branch_lines(*on,start,s.empty()?0.0:s.back(),p);
        const bool straight=lines.empty();
        if(straight) lines.push_back({{r.x,r.y},{r.x+std::cos(r.yaw),r.y+std::sin(r.yaw)}});
        for(const auto& line:lines) {
            along(line,s,xy,hh);
            for(std::size_t t=0;t<s.size();++t) {
                if(straight) hh[t]=r.yaw;
                else xy[t]={xy[t][0]+start.lat*-std::sin(hh[t]),xy[t][1]+start.lat*std::cos(hh[t])};
            }
            out.cen.insert(out.cen.end(),xy.begin(),xy.end());
            out.yaw.insert(out.yaw.end(),hh.begin(),hh.end());
            out.half.push_back({0.5*length,0.5*width});
            out.owner.push_back(std::int64_t(o));
            out.speed.push_back(std::max(r.v,0.0));
        }
    }
    return out;
}

// ---- Stations ---------------------------------------------------------------------------------------------
struct Stations {
    // Optional next exit, independent of immediate left/right lane availability.
    double exit_delta=0,exit_distance_m=-1;
    std::vector<double> width,left,right,edge_left,edge_right,v_ref;
    std::vector<std::uint8_t> junction,covered,own_on,left_on,right_on;
};

// Forward fill, then backward fill, of NaNs; all NaN stays NaN.
inline void fill_nan(std::vector<double>& a) {
    long first=-1;
    double last=kNaN;
    bool seen=false;
    for(std::size_t k=0;k<a.size();++k) {
        if(std::isfinite(a[k])) {last=a[k];if(!seen) first=long(k);seen=true;}
        else if(seen) a[k]=last;
    }
    if(seen) for(long k=0;k<first;++k) a[std::size_t(k)]=a[std::size_t(first)];
}
// Forward fill of NaN runs no longer than max_gap stations that follow a value.
inline void gap_fill(std::vector<double>& a,long max_gap) {
    long j=-1;
    for(long k=0;k<long(a.size());++k) {
        if(std::isfinite(a[std::size_t(k)])) j=k;
        else if(j>=0 && k-j<=max_gap) a[std::size_t(k)]=a[std::size_t(j)];
    }
}
// np.unwrap with the period 2 pi.
inline std::vector<double> unwrap(const std::vector<double>& p) {
    std::vector<double> up(p);
    double correct=0;
    for(std::size_t k=1;k<p.size();++k) {
        const double dd=p[k]-p[k-1];
        double ddmod=py_mod(dd-(-kPi),2*kPi)+(-kPi);
        if(ddmod==-kPi && dd>0) ddmod=kPi;
        double ph=ddmod-dd;
        if(std::abs(dd)<kPi) ph=0.0;
        correct+=ph;
        up[k]=p[k]+correct;
    }
    return up;
}

// The scorer and the operator can use different lateral accelerations on
// the same road. Both use this 10 m curvature and deceleration preview.
inline std::vector<double> curve_speeds(const double* heading,std::size_t n,double v_cap,const Params& p) {
    const auto h=unwrap(std::vector<double>(heading,heading+n));
    const long span=long(std::nearbyint(5.0/p.station_m)),nl=long(n);
    std::vector<double> v(n);
    for(long k=0;k<nl;++k) {
        const double kappa=span>0 && k>=span && k<nl-span ?
            std::abs(h[std::size_t(k+span)]-h[std::size_t(k-span)])/(double(2*span)*p.station_m):0.;
        v[std::size_t(k)]=std::fmin(v_cap,std::sqrt(p.lat_accel_max/std::max(kappa,1e-6)));
    }
    const double rise=2*p.preview_decel*p.station_m;
    for(long k=nl-2;k>=0;--k) {
        const double cap=std::sqrt(std::pow(v[std::size_t(k+1)],2.0)+rise);
        if(cap<v[std::size_t(k)]) v[std::size_t(k)]=cap;
    }
    return v;
}

// q: the path frame's (s, d, cos, sin) at every dense lane point, rows of stride q_stride in the dense order.
inline Stations build_stations(const Lanes& l,const std::vector<LaneInfo>& info,const double* pf_s,const double* pf_heading,std::size_t n,
                               const float* q,std::size_t q_stride,double set_speed,double speed_limit,const Params& p) {
    Stations st;
    st.width.assign(n,kNaN);
    st.left.assign(n,kNaN);
    st.right.assign(n,kNaN);
    st.junction.assign(n,0);
    std::vector<double> begin(n,kInf),end(n,-kInf);
    std::vector<std::uint8_t> own_cov(n,0),on0(n,0),on_l(n,0),on_r(n,0);
    const double s_first=pf_s[0],s_last=pf_s[n-1];
    const long nl=long(n);
    const std::size_t nd=l.dense_xy.size();
    std::vector<std::size_t> start(nd+1,0);
    for(std::size_t i=0;i<nd;++i) start[i+1]=start[i]+l.dense_xy[i].size();
    std::vector<double> ps,pd,pph;
    ps.resize(start[nd]);pd.resize(start[nd]);pph.resize(start[nd]);
    for(std::size_t k=0;k<start[nd];++k) {
        ps[k]=double(q[k]);
        pd[k]=double(q[q_stride+k]);
        pph[k]=std::atan2(double(q[3*q_stride+k]),double(q[2*q_stride+k]));
    }
    std::vector<std::pair<int,double>> band_l,band_r;
    for(std::size_t i=0;i<nd;++i) {
        const auto& li=info[std::size_t(l.dense_lane[i])];
        const double lw=li.width_m;
        double end_l=-kInf,end_r=-kInf;
        bool any_l=false,any_r=false;
        for(std::size_t k=start[i];k<start[i+1];++k) {
            const double s=ps[k],d=pd[k];
            if(!(std::cos(l.dense_h[i][k-start[i]]-pph[k])>p.same_heading_cos && std::abs(d)<p.same_offset_m && s>=s_first && s<=s_last)) continue;
            const long ks=long(std::nearbyint((s-s_first)/p.station_m));
            const std::size_t kk=std::size_t(ks);
            if(std::abs(d)<0.35*lw) {
                st.width[kk]=lw;
                own_cov[kk]=1;
                on0[kk]|=std::uint8_t(li.on_route);
                if(li.junction) {
                    st.junction[kk]=1;
                    begin[kk]=std::min(begin[kk],s);
                    end[kk]=std::max(end[kk],s);
                }
            }
            if(d>p.adj_band_lo*lw && d<p.adj_band_hi*lw) {
                st.left[kk]=std::isnan(st.left[kk])?d:std::fmin(st.left[kk],d);
                on_l[kk]|=std::uint8_t(li.on_route);
                end_l=any_l?std::max(end_l,s):s;
                any_l=true;
            }
            if(d<-p.adj_band_lo*lw && d>-p.adj_band_hi*lw) {
                st.right[kk]=std::isnan(st.right[kk])?d:std::fmax(st.right[kk],d);
                on_r[kk]|=std::uint8_t(li.on_route);
                end_r=any_r?std::max(end_r,s):s;
                any_r=true;
            }
        }
        if(any_l) band_l.emplace_back(int(i),end_l);
        if(any_r) band_r.emplace_back(int(i),end_r);
    }
    st.covered=own_cov;
    fill_nan(st.width);
    for(auto& w:st.width) if(!std::isfinite(w)) w=p.lane_width_default_m;
    if(nd) {
        for(int side:{1,-1}) {
            auto& arr=side>0?st.left:st.right;
            auto& on=side>0?on_l:on_r;
            std::vector<double> follow(n,kNaN);
            std::deque<std::tuple<int,double,int>> todo;
            for(const auto& [i,s_end]:(side>0?band_l:band_r)) todo.emplace_back(i,s_end,0);
            std::vector<std::uint8_t> seen(nd,0);
            while(!todo.empty()) {
                const auto [i,s_from,depth]=todo.front();
                todo.pop_front();
                if(i<0 || std::size_t(i)>=nd) throw std::out_of_range("lane successor index past the lane points");
                if(seen[std::size_t(i)]) continue;
                seen[std::size_t(i)]=1;
                const auto& li=info[std::size_t(l.dense_lane[std::size_t(i)])];
                const double lw=li.width_m;
                for(std::size_t k=start[std::size_t(i)];k<start[std::size_t(i)+1];++k) {
                    const double s=ps[k],d=pd[k];
                    if(!(std::cos(l.dense_h[std::size_t(i)][k-start[std::size_t(i)]]-pph[k])>0.0 && side*d>p.adj_band_hi*lw && std::abs(d)<p.follow_max_m
                         && s>s_from && s>=s_first && s<=s_last)) continue;
                    const std::size_t kk=std::size_t(std::nearbyint((s-s_first)/p.station_m));
                    double& f=follow[kk];
                    f=std::isnan(f)?d:(side>0?std::fmin(f,d):std::fmax(f,d));
                    on[kk]|=std::uint8_t(li.on_route);
                }
                if(depth<p.follow_depth)
                    for(int j:l.succ[std::size_t(l.dense_chunk[std::size_t(i)])])
                        if(l.chunk_dense[std::size_t(j)]>=0) todo.emplace_back(l.chunk_dense[std::size_t(j)],-kInf,depth+1);
            }
            for(std::size_t k=0;k<n;++k) if(!std::isfinite(arr[k]) && std::isfinite(follow[k])) arr[k]=follow[k];
        }
    }
    gap_fill(st.left,3);
    gap_fill(st.right,3);
    long last=-1;
    for(long k=0;k<nl;++k) if(st.covered[std::size_t(k)]) last=k;
    if(last>=0 && last<nl-1)
        for(long k=last+1;k<nl;++k) {st.left[std::size_t(k)]=st.left[std::size_t(last)];st.right[std::size_t(k)]=st.right[std::size_t(last)];}
    // Keep the support of each projected sample (half a station on either
    // side). Blend over the connecting lane width, with zero slope and
    // second derivative at both ends. Internal connector seams stay open.
    std::vector<double> room(n,0.);
    const double cell=.5*p.station_m;
    for(std::size_t first=0;first<n;) {
        if(!st.junction[first]) {++first;continue;}
        auto exit_index=first;
        while(exit_index+1<n && st.junction[exit_index+1]) ++exit_index;
        const auto reach=std::size_t(std::ceil(.5*std::max(st.width[first],st.width[exit_index])/p.station_m))+1;
        for(auto j=first>reach?first-reach:0;j<=std::min(exit_index+reach,n-1);++j) {
            const double inside=std::min((pf_s[j]-begin[first]+cell)/st.width[first],
                                         (end[exit_index]-pf_s[j]+cell)/st.width[exit_index]);
            const double u=std::clamp(.5+inside,0.,1.);
            room[j]=std::max(room[j],p.junction_room_m*u*u*u*(10+u*(6*u-15)));
        }
        first=exit_index+1;
    }
    st.edge_left.resize(n);
    st.edge_right.resize(n);
    for(std::size_t k=0;k<n;++k) {
        const double half=st.width[k]/2;
        st.edge_left[k]=(std::isfinite(st.left[k])?st.left[k]+half:half)+room[k];
        st.edge_right[k]=(std::isfinite(st.right[k])?st.right[k]-half:-half)-room[k];
    }
    const double v_cap=speed_limit>0?(set_speed<=speed_limit?set_speed:speed_limit):set_speed;
    st.v_ref=curve_speeds(pf_heading,n,v_cap,p);
    st.own_on=on0;
    st.left_on=on_l;
    st.right_on=on_r;
    return st;
}

// ---- Tracker seed ----------------------------------------------------------------------------------------
struct SeedParams {
    int horizon=80,steps=2,hold=1;
    double dt=0.2,lag=0.5;              // the tracker's step (steps x the rollout step) and dt / accel_lag_s
    double station_m=1.0;
    double pursuit_min_m=10.0,pursuit_s=1.8,pursuit_tau_s=0.3;
    double steer_rate_max=0.0,wheelbase_m=0.0,wheelbase_per_rad2=0.0,front_max=0.0;
    double idm_accel=1.0,stop_gain=1.5,stand_m=0.3,stand_decel=1.5,ego_front_m=5.2,stop_decel=1.5;
    double accel_min=-4.0,accel_max=1.2,preview_s=0.0;
};
inline constexpr int kSeedParamCount=22;
inline SeedParams seed_params_from(const double* v) {
    SeedParams p;
    p.horizon=int(v[0]);p.steps=int(v[1]);p.hold=int(v[2]);p.dt=v[3];p.lag=v[4];p.station_m=v[5];p.pursuit_min_m=v[6];
    p.pursuit_s=v[7];p.pursuit_tau_s=v[8];p.steer_rate_max=v[9];p.wheelbase_m=v[10];p.wheelbase_per_rad2=v[11];p.front_max=v[12];
    p.idm_accel=v[13];p.stop_gain=v[14];p.stand_m=v[15];p.stand_decel=v[16];p.ego_front_m=v[17];p.stop_decel=v[18];
    p.accel_min=v[19];p.accel_max=v[20];p.preview_s=v[21];
    return p;
}

// Nominal inputs out [B, horizon, 2] (front angle rate, acceleration request) for B branches: pure pursuit to
// the lateral target (targets [B, N] per station), IDM's free road term toward v_ref [N], and when faster than
// the speed preview_s ahead (at least pursuit_min_m; v_ref there, at least 0.5, and for a branch with a target in
// front-bumper s (lines [B], NaN none) beyond that point the lower of it and sqrt(2 stop_decel gap) there) at
// most the constant acceleration that reaches it by then. A branch with a target is no faster than
// sqrt(2 stop_decel gap), braking stand_decel within stand_m of it.
inline void tracker_seed(const SeedParams& p,const double* xy,const double* heading,const double* pf_s,std::size_t n,
                         const double* targets,const double* lines,std::size_t b_n,const double* v_ref,
                         double v0,double a0,double delta0,double* out) {
    const long nl=long(n);
    const std::size_t T=std::size_t(p.horizon);
    for(std::size_t b=0;b<b_n;++b) {
        double x=0,y=0,yaw=0,v=std::max(v0,0.0),acc=a0,delta=delta0;
        const double* tgt=targets+b*n;
        for(std::size_t t=0;t<T;t+=std::size_t(p.steps)) {
            std::size_t k=0;
            double best=kInf;
            for(std::size_t i=0;i<n;++i) {
                const double ex=xy[2*i]-x,ey=xy[2*i+1]-y;
                const double d2=ex*ex+ey*ey;
                if(d2<best) {best=d2;k=i;}
            }
            const double h=heading[k];
            const double s=pf_s[k]+std::cos(h)*(x-xy[2*k])+std::sin(h)*(y-xy[2*k+1]);
            const double look=std::max(p.pursuit_min_m,p.pursuit_s*v);
            const std::size_t kl=std::size_t(round_index((s+look-pf_s[0])/p.station_m,nl));
            const double hl=heading[kl];
            const double px=xy[2*kl]-tgt[kl]*std::sin(hl);
            const double py=xy[2*kl+1]+tgt[kl]*std::cos(hl);
            const double dx=px-x,dy=py-y;
            const double ly=-std::sin(yaw)*dx+std::cos(yaw)*dy;
            const double want=std::atan2(2*p.wheelbase_m*ly,dx*dx+dy*dy);
            const double rate=long(t)>=p.hold?std::min(std::max((want-delta)/p.pursuit_tau_s,-p.steer_rate_max),p.steer_rate_max):0.0;
            const std::size_t ks=std::size_t(round_index((s-pf_s[0])/p.station_m,nl));
            double a_cmd=p.idm_accel*(1-std::pow(v/std::max(v_ref[ks],0.5),4.0));
            if(p.preview_s>0) {
                const double ahead=std::max(p.pursuit_min_m,p.preview_s*v);
                double v_ahead=std::max(v_ref[std::size_t(round_index((s+ahead-pf_s[0])/p.station_m,nl))],0.5);
                const double gap=lines[b]-(s+p.ego_front_m);
                if(std::isfinite(lines[b]) && gap>ahead) v_ahead=std::min(v_ahead,std::sqrt(2*p.stop_decel*(gap-ahead)));
                if(v>v_ahead) a_cmd=std::min(a_cmd,(v_ahead*v_ahead-v*v)/(2*ahead));
            }
            if(std::isfinite(lines[b])) {
                const double gap=lines[b]-(s+p.ego_front_m);
                const double v_stop=std::sqrt(2*p.stop_decel*std::max(gap,0.0));
                a_cmd=gap>p.stand_m?std::min(a_cmd,p.stop_gain*(v_stop-v)):-p.stand_decel;
            }
            a_cmd=std::min(std::max(a_cmd,p.accel_min),p.accel_max);
            for(std::size_t q=t;q<std::min(T,t+std::size_t(p.steps));++q) {
                out[(b*T+q)*2]=rate;
                out[(b*T+q)*2+1]=a_cmd;
            }
            acc+=(a_cmd-acc)*p.lag;
            v=std::max(0.0,v+acc*p.dt);
            delta=std::min(std::max(delta+rate*p.dt,-p.front_max),p.front_max);
            const double w=std::tan(delta)/(p.wheelbase_m+p.wheelbase_per_rad2*(delta*delta));
            const double ds=v*p.dt;
            const double ym=yaw+w*ds/2;
            x+=std::cos(ym)*ds;
            y+=std::sin(ym)*ds;
            yaw+=w*ds;
        }
    }
}

}  // namespace planning::mppi_world
