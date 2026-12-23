#include "planning/yard_planner.hpp"

namespace planning {
namespace yard_detail {

Guide2d guide_2d(const YardGrid& f,double gx,double gy,double min_clear) {
    Guide2d H;H.x0=f.x0;H.y0=f.y0;H.nx=int(f.nx*f.res/H.cell)+1;H.ny=int(f.ny*f.res/H.cell)+1;
    H.h.assign(std::size_t(H.nx)*std::size_t(H.ny),1e6f);
    const auto ok=[&](int i,int j) {return f.clearance(H.x0+(i+.5)*H.cell,H.y0+(j+.5)*H.cell)>=min_clear;};
    using Q=std::pair<float,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    const int gi=int((gx-H.x0)/H.cell),gj=int((gy-H.y0)/H.cell);
    if(gi<0 || gj<0 || gi>=H.nx || gj>=H.ny) return H;
    H.h[std::size_t(gj)*std::size_t(H.nx)+std::size_t(gi)]=0;q.push({0.f,gj*H.nx+gi});
    const float diag=float(H.cell*std::sqrt(2.0)),side=float(H.cell);
    while(!q.empty()) {
        const auto [d,k]=q.top();q.pop();
        if(d>H.h[std::size_t(k)]) continue;
        const int i=k%H.nx,j=k/H.nx;
        for(int di=-1;di<=1;++di) for(int dj=-1;dj<=1;++dj) {
            if(!di && !dj) continue;
            const int a=i+di,b=j+dj;
            if(a<0 || b<0 || a>=H.nx || b>=H.ny || !ok(a,b)) continue;
            const float nd=d+((di && dj)?diag:side);
            auto& slot=H.h[std::size_t(b)*std::size_t(H.nx)+std::size_t(a)];
            if(nd<slot) {slot=nd;q.push({nd,b*H.nx+a});}
        }
    }
    return H;
}

GuidePose guide_pose(const YardGrid& f,double gx,double gy,double gth,double radius,double ahead,double behind,double half,double cap) {
    GuidePose H;H.x0=f.x0;H.y0=f.y0;H.cap=cap;
    H.nx=int(std::ceil(f.nx*f.res/H.cell));H.ny=int(std::ceil(f.ny*f.res/H.cell));
    const std::size_t n=std::size_t(H.nx)*std::size_t(H.ny)*std::size_t(H.nth);
    H.h.assign(n,1e6f);
    std::vector<std::int8_t> pass(n,-1);
    const double dth=2*kPi/H.nth;
    const auto ok=[&](int i,int j,int k) {
        auto& p=pass[H.id(i,j,k)];
        if(p<0) p=rect_clear(f,H.x0+(i+.5)*H.cell,H.y0+(j+.5)*H.cell,-kPi+k*dth,ahead,behind,half,-.25,.5)?1:0;
        return p==1;
    };
    const int gi=int(std::floor((gx-H.x0)/H.cell)),gj=int(std::floor((gy-H.y0)/H.cell)),gk=int(std::lround((wrap(gth)+kPi)/dth))%H.nth;
    if(gi<0 || gj<0 || gi>=H.nx || gj>=H.ny) return H;
    using Q=std::pair<float,std::size_t>;std::priority_queue<Q,std::vector<Q>,std::greater<>> q;
    H.h[H.id(gi,gj,gk)]=0;q.push({0.f,H.id(gi,gj,gk)});
    const double ds=std::max(1.6,radius*10*kPi/180);   // one 10 deg heading bin per arc step
    while(!q.empty()) {
        const auto [d,id]=q.top();q.pop();
        if(d>H.h[id]) continue;
        if(d>H.cap) break;
        const int i=int(id%std::size_t(H.nx)),j=int(id/std::size_t(H.nx)%std::size_t(H.ny)),k=int(id/(std::size_t(H.nx)*std::size_t(H.ny)));
        const double x=H.x0+(i+.5)*H.cell,y=H.y0+(j+.5)*H.cell,th=-kPi+k*dth;
        for(const int dir:{1,-1}) for(const double c:{-1/radius,0.0,1/radius}) {
            double nx_,ny_,nth_=th;
            if(c==0) {nx_=x+dir*ds*std::cos(th);ny_=y+dir*ds*std::sin(th);}
            else {nth_=th+dir*c*ds;nx_=x+(std::sin(nth_)-std::sin(th))/c;ny_=y-(std::cos(nth_)-std::cos(th))/c;}
            const int a=int(std::floor((nx_-H.x0)/H.cell)),b=int(std::floor((ny_-H.y0)/H.cell)),kk=int(std::lround((wrap(nth_)+kPi)/dth))%H.nth;
            if(a<0 || b<0 || a>=H.nx || b>=H.ny || !ok(a,b,kk)) continue;
            const float nd=d+float(ds);
            if(nd<H.h[H.id(a,b,kk)]) {H.h[H.id(a,b,kk)]=nd;q.push({nd,H.id(a,b,kk)});}
        }
    }
    return H;
}

bool guide_waypoint(const Guide2d& H,double x,double y,double back,double& wx,double& wy,double& wth) {
    if(H.nx<=0 || H.ny<=0) return false;
    const auto h=[&](int a,int b) {return H.h[std::size_t(b)*std::size_t(H.nx)+std::size_t(a)];};
    const auto inside=[&](int a,int b) {return a>=0 && b>=0 && a<H.nx && b<H.ny;};
    int i=int(std::floor((x-H.x0)/H.cell)),j=int(std::floor((y-H.y0)/H.cell));
    if(!inside(i,j)) return false;
    if(h(i,j)>=1e5f) {
        int bi=-1,bj=-1;float best=1e5f;
        for(int di=-6;di<=6;++di) for(int dj=-6;dj<=6;++dj) if(inside(i+di,j+dj) && h(i+di,j+dj)<best) {best=h(i+di,j+dj);bi=i+di;bj=j+dj;}
        if(bi<0) return false;
        i=bi;j=bj;
    }
    std::vector<std::pair<int,int>> path{{i,j}};
    while(h(i,j)>back) {
        int bi=i,bj=j;float best=h(i,j);
        for(int di=-1;di<=1;++di) for(int dj=-1;dj<=1;++dj) if((di || dj) && inside(i+di,j+dj) && h(i+di,j+dj)<best) {best=h(i+di,j+dj);bi=i+di;bj=j+dj;}
        if(bi==i && bj==j) return false;
        i=bi;j=bj;path.push_back({i,j});
    }
    wx=H.x0+(i+.5)*H.cell;wy=H.y0+(j+.5)*H.cell;
    double along=0;std::size_t k=path.size()-1;
    while(k>0 && along<6) {along+=H.cell*std::hypot(double(path[k].first-path[k-1].first),double(path[k].second-path[k-1].second));--k;}
    if(along<2) return false;
    wth=std::atan2(wy-(H.y0+(path[k].second+.5)*H.cell),wx-(H.x0+(path[k].first+.5)*H.cell));
    return true;
}

bool dubins(const control::RigPose& a,const control::RigPose& b,double R,double ds,std::vector<std::array<double,4>>& out) {
    const auto m2=[](double x) {x=std::fmod(x,2*kPi);return x<0?x+2*kPi:x;};
    const double dx=b.x-a.x,dy=b.y-a.y,d=std::hypot(dx,dy)/R,th=std::atan2(dy,dx);
    const double al=m2(a.yaw-th),be=m2(b.yaw-th);
    const double sa=std::sin(al),sb=std::sin(be),ca=std::cos(al),cb=std::cos(be),cab=std::cos(al-be);
    struct Word {double t,p,q;std::array<int,3> k;};std::vector<Word> words;
    {const double p2=2+d*d-2*cab+2*d*(sa-sb);if(p2>=0) {const double tmp=std::atan2(cb-ca,d+sa-sb);words.push_back({m2(-al+tmp),std::sqrt(p2),m2(be-tmp),{1,0,1}});}}
    {const double p2=2+d*d-2*cab+2*d*(sb-sa);if(p2>=0) {const double tmp=std::atan2(ca-cb,d-sa+sb);words.push_back({m2(al-tmp),std::sqrt(p2),m2(-be+tmp),{-1,0,-1}});}}
    {const double p2=-2+d*d+2*cab+2*d*(sa+sb);if(p2>=0) {const double p=std::sqrt(p2);const double tmp=std::atan2(-ca-cb,d+sa+sb)-std::atan2(-2.0,p);words.push_back({m2(-al+tmp),p,m2(-m2(be)+tmp),{1,0,-1}});}}
    {const double p2=-2+d*d+2*cab-2*d*(sa+sb);if(p2>=0) {const double p=std::sqrt(p2);const double tmp=std::atan2(ca+cb,d-sa-sb)-std::atan2(2.0,p);words.push_back({m2(al-tmp),p,m2(be-tmp),{-1,0,1}});}}
    std::sort(words.begin(),words.end(),[](const Word& x,const Word& y) {return x.t+x.p+x.q<y.t+y.p+y.q;});
    for(const auto& w:words) {
        out.clear();double x=a.x,y=a.y,h=a.yaw;
        const std::array<double,3> len{w.t*R,w.p*R,w.q*R};
        std::size_t first=0;while(first<2 && len[first]<ds/2) ++first;
        out.push_back({x,y,h,w.k[first]/R});
        for(std::size_t s=0;s<3;++s) {
            const double k=w.k[s]/R;const int n=int(std::ceil(len[s]/ds));
            for(int i=0;i<n;++i) {
                const double l=len[s]/n;
                if(k==0) {x+=l*std::cos(h);y+=l*std::sin(h);}
                else {const double h2=h+k*l;x+=(std::sin(h2)-std::sin(h))/k;y-=(std::cos(h2)-std::cos(h))/k;h=h2;}
                out.push_back({x,y,h,k});
            }
        }
        if(std::hypot(x-b.x,y-b.y)<.02 && std::abs(wrap(h-b.yaw))<.01) return true;
    }
    return false;
}

std::pair<control::RigState,double> Search::steady(double k) const {
    const double f=std::clamp(k/.001+200,0.0,399.999);const auto i=std::size_t(f);const double t=f-double(i);
    const auto& [a,delta_a]=steady_[i];
    const auto& [b,delta_b]=steady_[i+1];
    control::RigState state;
    state.hitch=std::lerp(a.hitch,b.hitch,t);
    for(std::size_t j=0;j<m_.following_trailers.size();++j)
        state.following_hitches[j]=std::lerp(a.following_hitches[j],b.following_hitches[j],t);
    return {state,std::lerp(delta_a,delta_b,t)};
}

bool Search::entry_ref(const control::RigPose& from,const LeadGoal& goal,double R,double pre,std::vector<RefPoint>& ref,double max_len,int d,bool tail_reference) const {
    std::vector<std::array<double,4>> path;
    const double ux=std::cos(goal.th),uy=std::sin(goal.th);
    const double heading_shift=d<0?kPi:0;
    if(std::hypot(from.x-goal.x+d*pre*ux,from.y-goal.y+d*pre*uy)>max_len) return false;
    if(!dubins({from.x,from.y,from.yaw+heading_shift},{goal.x-d*pre*ux,goal.y-d*pre*uy,goal.th+heading_shift},R,p_.sub_m,path)) return false;
    if(double(path.size())*p_.sub_m+pre>max_len) return false;
    for(double s=p_.sub_m;s<=pre+1e-9;s+=p_.sub_m) path.push_back({goal.x-d*(pre-s)*ux,goal.y-d*(pre-s)*uy,goal.th+heading_shift,0.0});
    const long half=std::lround(p_.smooth_m/2/p_.sub_m);
    const long n=long(path.size());
    ref.clear();
    for(long i=0;i<n;++i) {
        double sum=0;long cnt=0;
        for(long j=i-half;j<=i+half;++j) {sum+=path[std::size_t(std::clamp(j,0L,n-1))][3];++cnt;}
        const double k=d*sum/double(cnt);
        const auto& q=path[std::size_t(i)];
        const auto [hitches,front]=tail_reference?steady(k):std::pair{control::RigState{},m_.front_for_curvature(k)};
        ref.push_back({q[0],q[1],wrap(q[2]-heading_shift),front,hitches});
    }
    return true;
}

bool Search::follow(control::RigState s,double front,const std::vector<RefPoint>& ref,const LeadGoal& goal,Segment& out,bool cusp,int d) const {
    const double amax=p_.front_fraction*m_.front_max(),rate=(d>0?p_.rate_forward_per_m:p_.rate_reverse_per_m)*p_.sub_m;
    const auto& K=d>0?g_.tractor_forward:trailer_?g_.trailer_reverse:g_.tractor_reverse;
    const double ux=std::cos(goal.th),uy=std::sin(goal.th);
    std::size_t j=0;
    for(int n=0;n<1500;++n) {
        const auto end=lead(s);
        const auto p=d>0?control::RigPose{s.x,s.y,s.yaw}:end;
        double bd=1e18;std::size_t bj=j;
        for(std::size_t k=j;k<ref.size() && k<j+40;++k) {const double dd=std::hypot(p.x-ref[k].x,p.y-ref[k].y);if(dd<bd) {bd=dd;bj=k;}}
        j=bj;
        const double along=(end.x-goal.x)*ux+(end.y-goal.y)*uy;
        if(j+3>=ref.size() && d*along>=0) {
            const double lat=-(end.x-goal.x)*uy+(end.y-goal.y)*ux;
            const double eth=trailer_?control::trailer_yaw_error(s,m_,goal.th):wrap(end.yaw-goal.th);
            return std::abs(lat)<=p_.cl_lateral_m && std::abs(eth)<=p_.cl_yaw_rad &&
                   (!trailer_ || s.max_articulation(m_)<=p_.cl_hitch_rad) && collision_free(s,m_,body_,trailer_,w_,margin);
        }
        const auto& r=ref[j];
        const double lat=-(p.x-r.x)*std::sin(r.th)+(p.y-r.y)*std::cos(r.th),eth=wrap(p.yaw-r.th);
        if(std::abs(lat)>p_.follow_lateral_m) return false;
        const double cmd=std::clamp(r.front-K.feedback(lat,eth,s,r.articulation),-amax,amax);
        front=(n==0 && cusp)?cmd:front+std::clamp(cmd-front,-rate,rate);
        control::rig_step(s,d,front,p_.sub_m,m_,trailer_);
        if(trailer_ && s.max_articulation(m_)>(d<0?std::min(p_.hitch_max_rad,p_.reverse_hitch_limit_rad):p_.hitch_max_rad)) return false;
        if(n%2==1 && !collision_free(s,m_,body_,trailer_,w_,margin)) return false;
        out.push_back({s,front,d});
    }
    return false;
}

bool Search::line(control::RigState s,double front,int d,const LeadGoal& goal,Segment& out,bool cusp) const {
    const double amax=p_.front_fraction*m_.front_max();
    const double rate=(d>0?p_.rate_forward_per_m:p_.rate_reverse_per_m)*p_.sub_m;
    const auto& K=trailer_?(d>0?g_.trailer_forward:g_.trailer_reverse):(d>0?g_.tractor_forward:g_.tractor_reverse);
    const double ux=std::cos(goal.th),uy=std::sin(goal.th);
    double travelled=0;
    for(int n=0;n<1200;++n) {
        const auto p=lead(s);
        const double along=(p.x-goal.x)*ux+(p.y-goal.y)*uy,lat=-(p.x-goal.x)*uy+(p.y-goal.y)*ux,eth=wrap(p.yaw-goal.th);
        if((d<0 && along<=0) || (d>0 && along>=0)) {
            const double yaw_error=trailer_?control::trailer_yaw_error(s,m_,goal.th):eth;
            return std::abs(lat)<=p_.cl_lateral_m && std::abs(yaw_error)<=p_.cl_yaw_rad &&
                   (!trailer_ || s.max_articulation(m_)<=p_.cl_hitch_rad) && collision_free(s,m_,body_,trailer_,w_,margin);
        }
        const double cmd=std::clamp(-K.feedback(lat,eth,s),-amax,amax);
        front=(n==0 && cusp)?cmd:front+std::clamp(cmd-front,-rate,rate);
        control::rig_step(s,d,front,p_.sub_m,m_,trailer_);travelled+=p_.sub_m;
        if(trailer_ && s.max_articulation(m_)>(d<0?std::min(p_.hitch_max_rad,p_.reverse_hitch_limit_rad):p_.hitch_max_rad)) return false;
        if(n%2==1 && !collision_free(s,m_,body_,trailer_,w_,margin)) return false;
        out.push_back({s,front,d});
        if(travelled>90) return false;
    }
    return false;
}

StageResult Search::run(const control::RigState& start,double start_front,const LeadGoal& goal,const Guide2d& H,const GuidePose& P,int start_dir,const Waypoint* wp) const {
    const auto t0=std::chrono::steady_clock::now();
    const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
    StageResult out;
    // rev_turn: the tractor's heading changes summed while reversing since the last forward move of at
    // least reverse_turn_reset_m; fwd: the forward distance since the last reverse.
    struct Node {control::RigState s;double front,front0;int dir;double g,f;int parent;double rev_turn,fwd;};
    std::vector<Node> nodes;nodes.reserve(1<<16);
    struct Key {
        std::uint64_t tractor_and_first;
        std::array<std::uint8_t,control::kMaxRigTrailers-1> following{};
        bool operator==(const Key&) const=default;
    };
    const auto hash=[count=trailer_?m_.following_trailers.size():0](const Key& k) {
        auto value=k.tractor_and_first;
        for(std::size_t j=0;j<count;++j) value=value*257+k.following[j];
        return std::hash<std::uint64_t>{}(value);
    };
    std::unordered_map<Key,int,decltype(hash)> best(0,hash);best.reserve(1<<17);
    std::unordered_set<Key,decltype(hash)> tried(0,hash),tried_dubins(0,hash);
    using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<>> open;
    const double amax=p_.front_fraction*m_.front_max();
    const double hitch_lim=std::max(p_.hitch_max_rad,start.max_articulation(m_)+5*kPi/180);
    const double reverse_hitch_lim=std::min(hitch_lim,p_.reverse_hitch_limit_rad);
    const auto heur=[&](const control::RigState& s) {
        const auto r=lead(s);
        if(wp) {const double e=std::hypot(r.x-wp->x,r.y-wp->y);double h2=H.at(r.x,r.y);if(h2>=1e5) return e+20;return std::max(h2-wp->back,e);}
        const double e=std::hypot(r.x-goal.x,r.y-goal.y);
        double h2=H.at(r.x,r.y);if(h2>=1e5) h2=e+20;
        return std::max({h2,std::min(P.at(r.x,r.y,r.yaw),P.cap),e});
    };
    const double gx0=w_.grid.x0,gy0=w_.grid.y0;
    const auto key=[&](const control::RigState& s,int dir) {
        const auto ix=std::uint64_t(std::int64_t(std::floor((s.x-gx0)/p_.cell_m))+32768)&0xFFFF,iy=std::uint64_t(std::int64_t(std::floor((s.y-gy0)/p_.cell_m))+32768)&0xFFFF;
        const auto it=std::uint64_t(std::int64_t(std::floor((wrap(s.yaw)+kPi)/p_.yaw_bin_rad)))&0xFF,ib=std::uint64_t(std::int64_t(std::floor((s.hitch+kPi)/p_.hitch_bin_rad)))&0xFF;
        Key key{(((ix<<16|iy)<<8|it)<<8|ib)<<1|std::uint64_t(dir>0?1:0)};
        if(trailer_) for(std::size_t j=0;j<m_.following_trailers.size();++j)
            key.following[j]=std::uint8_t(int(std::floor((s.following_hitches[j]+kPi)/p_.hitch_bin_rad))&0xFF);
        return key;
    };
    // Bins of the closed-loop tries (each tried once per bin), on absolute coordinates as the study.
    const auto coarse_key=[&](const control::RigState& s,double cell,double bin,int dir) {
        auto coarse=s;
        coarse.x=std::floor(s.x/cell)*cell;coarse.y=std::floor(s.y/cell)*cell;
        coarse.yaw=std::floor(s.yaw/bin)*bin;coarse.hitch=std::floor(s.hitch/bin)*bin;
        if(trailer_) for(std::size_t j=0;j<m_.following_trailers.size();++j)
            coarse.following_hitches[j]=std::floor(s.following_hitches[j]/bin)*bin;
        return key(coarse,dir);
    };
    if(!collision_free(start,m_,body_,trailer_,w_,0)) {out.why="start in collision";return out;}
    nodes.push_back({start,start_front,start_front,start_dir,0,p_.h_weight*heur(start),-1,0,0});
    open.push({nodes[0].f,0});
    const std::array<double,7> full{-1,-.66,-.33,0,.33,.66,1};
    const std::array<double,5> ramps{-1,-.5,0,.5,1};
    const bool cheapest=!wp && (trailer_?p_.cheapest_goal_park:p_.cheapest_goal_couple);
    const double turn_max=trailer_?p_.reverse_turn_max_park_rad:p_.reverse_turn_max_couple_rad;
    int goal_node=-1;Segment tail;
    double goal_cost=std::numeric_limits<double>::infinity(),first_goal_s=0;int first_goal_expansions=0;
    // A closed-loop path from node i: its cost as primitives are costed; kept when within the reverse
    // turn limit and cheaper than the goal so far. True when kept.
    const auto offer=[&](int i,Segment& seg) {
        if(seg.empty()) return false;
        const Node& n=nodes[std::size_t(i)];
        const int d=seg.front().dir;
        double c=(n.dir!=d && n.dir!=0)?p_.w_switch:0,front=n.front,yaw=n.s.yaw,turn=n.rev_turn;
        for(const auto& q:seg) {
            c+=p_.sub_m*(d<0?p_.w_reverse:1)+p_.w_steer*std::abs(q.front)/amax*p_.sub_m+p_.w_dsteer*std::abs(q.front-front)/amax+p_.w_hitch*q.s.max_articulation(m_)*p_.sub_m;
            if(d<0) turn+=std::abs(wrap(q.s.yaw-yaw));
            front=q.front;yaw=q.s.yaw;
        }
        if(turn>turn_max || n.g+c>=goal_cost) return false;
        if(goal_node<0) {first_goal_s=elapsed();first_goal_expansions=out.expansions;}
        goal_node=i;goal_cost=n.g+c;tail=std::move(seg);
        return true;
    };
    const int subs=int(std::lround(p_.step_m/p_.sub_m));
    while(!open.empty()) {
        const auto [f,i]=open.top();open.pop();
        if(f>nodes[std::size_t(i)].f+1e-9) continue;
        if(cheapest && goal_node>=0) {
            if(f>=goal_cost) break;
            if(double(out.expansions-first_goal_expansions)>std::max(p_.goal_extra_ratio*first_goal_expansions,double(p_.goal_extra_min))) break;
            if(elapsed()-first_goal_s>p_.goal_extra_s) break;
        }
        if(++out.expansions>p_.max_expansions) {out.why="expansion limit";break;}
        if((out.expansions&255)==0 && elapsed()>p_.time_limit_s) {out.why="time limit";break;}
        const Node n=nodes[std::size_t(i)];
        const double articulation=n.s.max_articulation(m_);
        if(wp) {   // stage A: at the waypoint
            const auto q=lead(n.s);
            if(i>0 && std::hypot(q.x-wp->x,q.y-wp->y)<=wp->radius && std::abs(wrap(q.yaw-wp->th))<=wp->yaw_tol && (!trailer_ || articulation<=wp->hitch_tol)) {goal_node=i;break;}
        }
        // Closed-loop expansion to the goal.
        const auto r=lead(n.s);
        const double ux=std::cos(goal.th),uy=std::sin(goal.th);
        const double along=(r.x-goal.x)*ux+(r.y-goal.y)*uy,lat=-(r.x-goal.x)*uy+(r.y-goal.y)*ux,eth=wrap(r.yaw-goal.th);
        bool here=false;
        // A closed-loop path of at least len m from here cannot beat the goal so far.
        const auto beaten=[&](double len,int d) {return cheapest && goal_node>=0 && n.g+len*(d<0?p_.w_reverse:1)>=goal_cost;};
        for(const int d:{-1,1}) {
            if(wp) break;
            if(d>0 && (!trailer_ || !p_.forward_entry)) continue;
            const bool cone=d<0?(along>.5 && along<60 && std::abs(lat)<15 && std::abs(eth)<80*kPi/180):(along<-1 && along>-60 && std::abs(lat)<10 && std::abs(eth)<60*kPi/180);
            if(!cone || (trailer_ && articulation>40*kPi/180) || beaten(std::abs(along),d)) continue;
            if(!tried.insert(coarse_key(n.s,2.0,15*kPi/180,d)).second) continue;
            ++out.cl_tries;
            Segment seg;
            if(line(n.s,n.front,d,goal,seg,n.dir!=d) && offer(i,seg)) {here=true;if(!cheapest) break;}
        }
        for(const int d:{1,-1}) {
            if(wp || (here && !cheapest) || !p_.curved_entry || (trailer_ && articulation>=25*kPi/180)) break;
            if(d>0 && (!trailer_ || m_.following_trailers.empty() || !p_.forward_entry || along>=0 || std::abs(eth)>=kPi/2)) continue;
            const double distance=std::hypot(r.x-goal.x,r.y-goal.y);
            if(distance>=(d>0?p_.guide_cap_m:45) || beaten(distance,d)) continue;
            const bool tail_reference=trailer_ && d<0;
            const double tractor_ahead=d>0?m_.last_kingpin_behind_base_m()-m_.rear_point_behind_base_m+m_.trailer_link(m_.trailer_count()-1).wheelbase_m:0;
            const auto from=d>0?control::RigPose{n.s.x,n.s.y,n.s.yaw}:r;
            const LeadGoal ref_goal{tail_reference,goal.x+tractor_ahead*ux,goal.y+tractor_ahead*uy,goal.th};
            if(tried_dubins.insert(coarse_key(n.s,1.5,10*kPi/180,d)).second) {
                for(const double R:tail_reference?p_.radii_trailer:p_.radii_tractor) {
                    for(const double pre:trailer_?p_.straight_trailer:p_.straight_tractor) {
                        std::vector<RefPoint> refpath;
                        if(!entry_ref(from,ref_goal,R,pre+tractor_ahead,refpath,d>0?p_.guide_cap_m:60,d,tail_reference) || beaten(.9*p_.sub_m*double(refpath.size()),d)) continue;
                        ++out.cl_tries;
                        Segment seg;
                        if(follow(n.s,n.front,refpath,goal,seg,n.dir!=d,d) && offer(i,seg)) {here=true;if(!cheapest) break;}
                    }
                    if(here && !cheapest) break;
                }
            }
        }
        if(goal_node>=0 && !cheapest) break;
        for(const int d:{1,-1}) {
            if(wp && d<0 && p_.two_stage_forward_only) continue;
            if(d<0 && trailer_ && articulation>reverse_hitch_lim) continue;
            const bool cusp=n.dir!=d;
            const double rate=(d>0?p_.rate_forward_per_m:p_.rate_reverse_per_m)*p_.step_m;
            std::vector<double> ends;
            if(cusp) for(const double a:full) ends.push_back(a*amax);
            else for(const double a:ramps) {const double e=std::clamp(n.front+a*rate,-amax,amax);if(ends.empty() || std::abs(ends.back()-e)>1e-6) ends.push_back(e);}
            for(const double a1:ends) {
                const double a0=cusp?a1:n.front;
                control::RigState s=n.s;bool ok=true;double hitch_cost=0,turn=n.rev_turn;
                for(int k=1;k<=subs;++k) {
                    const double a=a0+(a1-a0)*(k-.5)/subs,yaw=s.yaw;
                    control::rig_step(s,d,a,p_.sub_m,m_,trailer_);
                    const double angle=s.max_articulation(m_);
                    if(trailer_ && angle>(d<0?reverse_hitch_lim:hitch_lim)) {ok=false;break;}
                    if(d<0 && (turn+=std::abs(wrap(s.yaw-yaw)))>turn_max) {ok=false;break;}
                    hitch_cost+=angle*p_.sub_m;
                    if((k%2==0 || k==subs) && !collision_free(s,m_,body_,trailer_,w_,margin)) {ok=false;break;}
                }
                if(!ok) continue;
                const double g=n.g+p_.step_m*(d<0?p_.w_reverse:1)+(cusp && n.dir!=0?p_.w_switch:0)+p_.w_steer*std::abs(a1)/amax*p_.step_m
                               +p_.w_dsteer*std::abs(a1-n.front)/amax+p_.w_hitch*hitch_cost;
                const auto k=key(s,d);
                const auto it=best.find(k);
                if(it!=best.end() && nodes[std::size_t(it->second)].g<=g) continue;
                const double fwd=d>0?(n.dir>0?n.fwd:0)+p_.step_m:0;
                nodes.push_back({s,a1,a0,d,g,g+p_.h_weight*heur(s),i,fwd>=p_.reverse_turn_reset_m?0:turn,fwd});
                best[k]=int(nodes.size()-1);
                open.push({nodes.back().f,int(nodes.size()-1)});
            }
        }
    }
    out.ms=elapsed()*1000;
    if(goal_node<0) {if(out.why.empty()) out.why="no path";return out;}
    out.why.clear();
    // Rebuild the points of each primitive from its parent, then the closed-loop tail.
    std::vector<int> chain;for(int k=goal_node;k>=0;k=nodes[std::size_t(k)].parent) chain.push_back(k);
    std::reverse(chain.begin(),chain.end());
    std::vector<PathPoint> pts;
    pts.push_back({start,start_front,0});
    for(std::size_t c=1;c<chain.size();++c) {
        const auto& nd=nodes[std::size_t(chain[c])];control::RigState s=nodes[std::size_t(chain[c-1])].s;
        for(int k=1;k<=subs;++k) {const double a=nd.front0+(nd.front-nd.front0)*(k-.5)/subs;control::rig_step(s,nd.dir,a,p_.sub_m,m_,trailer_);pts.push_back({s,a,nd.dir});}
    }
    for(const auto& p:tail) pts.push_back(p);
    // Segments split where the direction changes; each starts at the previous segment's end state.
    for(std::size_t k=1;k<pts.size();++k) {
        if(out.segments.empty() || out.segments.back().back().dir!=pts[k].dir) {
            out.segments.emplace_back();
            auto first=pts[k-1];first.dir=pts[k].dir;first.front=pts[k].front;
            out.segments.back().push_back(first);
        }
        out.segments.back().push_back(pts[k]);
    }
    out.ok=!out.segments.empty();
    if(!out.ok) out.why="empty path";
    return out;
}

}  // namespace yard_detail
}  // namespace planning

namespace planning {

void YardPlanner::prepare(std::shared_ptr<const YardWorld> world,const YardGoal& goal) {
    const auto t0=std::chrono::steady_clock::now();
    world_=std::move(world);goal_=goal;
    trailer_=goal.mode==YardMode::Park;
    const double ux=std::cos(goal.yaw_rad),uy=std::sin(goal.yaw_rad);
    const auto last=m_.trailer_link(m_.trailer_count()-1);
    if(trailer_) {
        const double a=m_.park_ref_behind_kingpin_m-last.wheelbase_m;
        lead_={true,goal.x_m+a*ux,goal.y_m+a*uy,goal.yaw_rad};
    } else {
        const double a=m_.hitch_offset_m+p_.couple_fifth_wheel_ahead_m;
        lead_={false,goal.x_m+a*ux,goal.y_m+a*uy,goal.yaw_rad};
    }
    goal_depth_=0;goal_hitch_=0;
    if(!world_) {prepare_ms_=0;return;}
    // The rig standing at the goal: park and exit,
    // the trailer on the goal (its parking reference point on the goal point) with the tractor turned
    // about the kingpin by a hitch angle of 0, +-5, ... +-goal_hitch_check_rad; couple, the tractor with the
    // fifth wheel on the kingpin. Blocked at every angle (penetration() > 0): plan() fails at once.
    if(trailer_) {
        const double ahead=m_.park_ref_behind_base_m()-m_.fifth_wheel_behind_base_m();
        const double kx=goal.x_m+ahead*ux,ky=goal.y_m+ahead*uy;
        const int steps=int(std::floor(p_.goal_hitch_check_rad/(5*std::numbers::pi/180)+1e-9));
        goal_depth_=std::numeric_limits<double>::infinity();
        for(int k=0;k<=2*steps;++k) {
            const double b=(k%2?1:-1)*((k+1)/2)*5*std::numbers::pi/180,yaw=goal.yaw_rad+b;
            const double d=penetration({kx+m_.hitch_offset_m*std::cos(yaw),ky+m_.hitch_offset_m*std::sin(yaw),yaw,b},m_,true,*world_);
            if(d<goal_depth_) {goal_depth_=d;goal_hitch_=b;}
            if(d<=0) break;
        }
    } else goal_depth_=penetration({lead_.x,lead_.y,goal.yaw_rad,0},m_,false,*world_);
    if(goal_depth_>0) {   // plan() fails at once: no guides
        guide2d_={};guide_pose_={};
        prepare_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        return;
    }
    guide2d_=yard_detail::guide_2d(world_->grid,lead_.x,lead_.y,p_.guide_clearance_m);
    const double o=m_.rear_point_behind_base_m;
    if(trailer_) guide_pose_=yard_detail::guide_pose(world_->grid,lead_.x,lead_.y,lead_.th,p_.pose_radius_trailer_m,last.wheelbase_m+last.front_m,
                                                     last.rear_m-last.wheelbase_m,last.half_width_m,p_.guide_cap_m);
    else guide_pose_=yard_detail::guide_pose(world_->grid,lead_.x,lead_.y,lead_.th,p_.pose_radius_tractor_m,m_.front_m+o,m_.rear_m-o,m_.half_width_m,p_.guide_cap_m);
    prepare_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
}

YardPlan YardPlanner::plan(const YardStart& start,bool replan,std::uint64_t plan_id) const {
    YardPlan out;
    if(!world_) {out.why="not prepared";return out;}
    const auto s0=control::state_from_base(start.x_m,start.y_m,start.yaw_rad,trailer_?start.hitch_rad:0.0,m_,
                                          trailer_?start.following_hitches:control::FollowingHitches{});
    if(goal_depth_>0) {
        char text[160];
        if(trailer_) std::snprintf(text,sizeof text,"goal in collision (%.2f m deep at the least, hitch %.0f deg; every hitch within %.0f deg blocked)",
                                   goal_depth_,goal_hitch_*180/std::numbers::pi,p_.goal_hitch_check_rad*180/std::numbers::pi);
        else std::snprintf(text,sizeof text,"goal in collision (%.2f m deep)",goal_depth_);
        out.why=text;return out;
    }
    if(const double depth=penetration(s0,m_,trailer_,*world_);depth>0) {
        char text[80];std::snprintf(text,sizeof text,"start in collision (%.2f m deep)",depth);
        out.why=text;return out;
    }
    const auto t0=std::chrono::steady_clock::now();
    const auto elapsed=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
    const double total=replan?std::min(p_.time_limit_s,p_.replan_time_limit_s):p_.time_limit_s;
    const double fine=replan?p_.fine_time_s/2:p_.fine_time_s;
    const double margin=replan?std::min(p_.margin_m,p_.replan_margin_m):p_.margin_m;
    // Far (the header): the lead body's 2D distance at the start.
    const auto lead0=trailer_?control::trailer_axle_pose(s0,m_):control::RigPose{s0.x,s0.y,s0.yaw};
    const double far_m=guide2d_.at(lead0.x,lead0.y);
    const bool far_goal=p_.two_stage && !replan && p_.coarse && far_m>p_.two_stage_from_m && far_m<1e5;
    const auto limited=[](const yard_detail::StageResult& q) {return q.why=="time limit" || q.why=="expansion limit";};
    yard_detail::StageResult r;
    if(margin<p_.margin_m) r=search(s0,start.front_rad,start.direction,std::min(fine,total),0,p_.margin_m,out.stage);
    if(!r.ok) r=search(s0,start.front_rad,start.direction,p_.coarse?std::min(fine,total):total,p_.coarse?std::max(.5,total-fine):0,margin,out.stage);
    if(!r.ok && far_goal && limited(r) && p_.two_stage_extra_s>1) {
        const double until=elapsed()+p_.two_stage_extra_s;
        double wx=0,wy=0,wth=0;
        std::string why2;
        if(yard_detail::guide_waypoint(guide2d_,lead0.x,lead0.y,p_.two_stage_back_m,wx,wy,wth)) {
            yard_detail::Waypoint wp;wp.x=wx;wp.y=wy;wp.th=wth;wp.radius=p_.two_stage_radius_m;wp.yaw_tol=p_.two_stage_yaw_rad;
            wp.hitch_tol=p_.two_stage_hitch_rad;wp.back=p_.two_stage_back_m;
            YardPlannerSettings a_settings=p_;a_settings.time_limit_s=std::min(p_.two_stage_time_s,p_.two_stage_extra_s/2);
            if(p_.two_stage_coarse_a) {   // A on the coarse stage's grid (its cells, bins and heuristic weight)
                a_settings.cell_m=p_.coarse_cell_m;a_settings.yaw_bin_rad=p_.coarse_bin_rad;a_settings.hitch_bin_rad=p_.coarse_bin_rad;a_settings.h_weight=p_.coarse_h_weight;
            }
            yard_detail::Search a_search(m_,a_settings,*world_,trailer_,gains_,steady_,body_);a_search.margin=margin;
            auto a=a_search.run(s0,start.front_rad,lead_,guide2d_,guide_pose_,0,&wp);
            r.ms+=a.ms;r.expansions+=a.expansions;
            if(a.ok) {
                const auto& end=a.segments.back().back();
                const double rest_b=std::max(.5,until-elapsed());
                int stage_b=0;
                auto b=search(end.s,end.front,end.dir<0?-1:1,std::min(fine,rest_b),std::max(.5,rest_b-fine),margin,stage_b);
                r.ms+=b.ms;r.expansions+=b.expansions;r.cl_tries+=b.cl_tries;
                if(b.ok) {
                    auto segs=std::move(a.segments);
                    for(std::size_t k=0;k<b.segments.size();++k) {
                        auto& seg=b.segments[k];
                        if(k==0 && !segs.empty() && !seg.empty() && segs.back().back().dir==seg.front().dir) segs.back().insert(segs.back().end(),seg.begin()+1,seg.end());
                        else segs.push_back(std::move(seg));
                    }
                    r.segments=std::move(segs);r.ok=true;r.why.clear();out.stage=3;
                } else why2="from the waypoint: "+b.why;
            } else why2="to the waypoint: "+a.why;
        } else why2="no waypoint on the 2D guide";
        if(!r.ok) r.why+=" (two stages: "+why2+")";
    }
    out.ms=r.ms;out.expansions=r.expansions;out.cl_tries=r.cl_tries;
    if(!r.ok) {
        out.why=r.why;
        if(trailer_ && s0.max_articulation(m_)>p_.reverse_hitch_limit_rad) {
            char text[160];
            std::snprintf(text,sizeof text," (hitch angle %.0f deg, over the %.0f deg reverse limit: forward moves only from here)",
                          s0.max_articulation(m_)*180/std::numbers::pi,p_.reverse_hitch_limit_rad*180/std::numbers::pi);
            out.why+=text;
        }
        return out;
    }
    out.cusps=int(r.segments.size())-1;
    out.trajectory=to_trajectory(r.segments,plan_id);
    if(!out.trajectory.points.empty()) out.length_m=out.trajectory.points.back().s_m;
    out.ok=true;
    return out;
}

yard_detail::StageResult YardPlanner::search(const control::RigState& s0,double front,int start_dir,double fine_s,double coarse_s,double margin,int& stage) const {
    YardPlannerSettings fine_settings=p_;
    fine_settings.time_limit_s=fine_s;
    yard_detail::Search fine_search(m_,fine_settings,*world_,trailer_,gains_,steady_,body_);fine_search.margin=margin;
    auto r=fine_search.run(s0,front,lead_,guide2d_,guide_pose_,start_dir);
    stage=1;
    if(!r.ok && coarse_s>0 && (r.why=="time limit" || r.why=="expansion limit")) {
        YardPlannerSettings coarse_settings=p_;
        coarse_settings.time_limit_s=coarse_s;
        coarse_settings.cell_m=p_.coarse_cell_m;coarse_settings.yaw_bin_rad=p_.coarse_bin_rad;coarse_settings.hitch_bin_rad=p_.coarse_bin_rad;
        coarse_settings.h_weight=p_.coarse_h_weight;
        yard_detail::Search coarse_search(m_,coarse_settings,*world_,trailer_,gains_,steady_,body_);coarse_search.margin=margin;
        auto q=coarse_search.run(s0,front,lead_,guide2d_,guide_pose_,start_dir);
        q.ms+=r.ms;q.expansions+=r.expansions;q.cl_tries+=r.cl_tries;
        r=std::move(q);stage=2;
    }
    return r;
}

double YardPlanner::penetration(const control::RigState& s,const control::RigModel& m,bool trailer,const YardWorld& w) {
    double worst=0;
    const auto scan=[&](double x,double y,double th,double ahead,double behind,double half) {
        const double c=std::cos(th),sn=std::sin(th);
        for(double a=-behind;a<=ahead+1e-9;a+=.25) for(double b=-half;b<=half+1e-9;b+=half/5)
            worst=std::max(worst,w.grid.penetration(x+a*c-b*sn,y+a*sn+b*c));
    };
    const auto base=control::base_pose(s,m);
    scan(base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m);
    if(w.low) worst=std::max(worst,yard_box_overlap({base.x,base.y,base.yaw,m.front_m,m.rear_m,m.half_width_m},*w.low));
    if(w.nose) worst=std::max(worst,yard_box_overlap({base.x,base.y,base.yaw,m.front_m,-m.cab_back_m,m.half_width_m},*w.nose));
    if(trailer) control::visit_trailers(s,m,[&](std::size_t,const control::RigPose& k,const control::TrailerLink& link) {
        scan(k.x,k.y,k.yaw,link.front_m,link.rear_m,link.half_width_m);
        const auto& box=link.chassis;
        if(box.half_width_m>0) scan(k.x,k.y,k.yaw,box.front_m,box.rear_m,box.half_width_m);
        return true;
    });
    return worst;
}

control::Trajectory YardPlanner::to_trajectory(const std::vector<yard_detail::Segment>& segs,std::uint64_t plan_id) const {
    control::Trajectory t;
    t.source=trailer_?control::TrajectorySource::YardPark:control::TrajectorySource::YardCouple;
    t.plan_id=plan_id;t.stop_at_end=true;t.model=m_;
    t.goal_kind=trailer_?control::TrajectoryGoal::TrailerSpot:control::TrajectoryGoal::Kingpin;
    t.goal_x_m=goal_.x_m;t.goal_y_m=goal_.y_m;t.goal_yaw_rad=control::wrap_angle(goal_.yaw_rad);
    if(trailer_) {t.tol_long_m=p_.park_tol_long_m;t.tol_lat_m=p_.park_tol_lat_m;t.tol_yaw_rad=p_.park_tol_yaw_rad;t.hitch_offset_m=m_.hitch_offset_m;t.trailer_wheelbase_m=m_.trailer_wheelbase_m;}
    else {t.tol_long_m=p_.couple_tol_long_m;t.tol_lat_m=p_.couple_tol_lat_m;t.tol_yaw_rad=p_.couple_tol_yaw_rad;}
    double s=0;bool have=false;double px=0,py=0;
    for(const auto& seg:segs) {
        const std::size_t begin=t.points.size();
        for(const auto& q:seg) {
            const auto b=control::base_pose(q.s,m_);
            if(have) s+=std::hypot(b.x-px,b.y-py);
            px=b.x;py=b.y;have=true;
            control::TrajectoryPoint p;
            p.s_m=s;p.x_m=b.x;p.y_m=b.y;p.yaw_rad=control::wrap_angle(b.yaw);
            p.hitch_rad=trailer_?control::wrap_angle(q.s.hitch):control::kTrajectoryNaN;
            if(trailer_) p.following_hitches=q.s.following_hitches;
            p.steer_wheel_rad=q.front;p.curvature_per_m=m_.base_curvature(m_.curvature(q.front));
            p.direction=q.dir>0?1:-1;
            t.points.push_back(p);
        }
        // Speed: cruise, braking at a_stop to 0 at the segment's end.
        const int dir=t.points.back().direction;
        const double cruise=dir>0?p_.v_forward_mps:p_.v_reverse_mps,end_s=t.points.back().s_m;
        for(std::size_t k=begin;k<t.points.size();++k) {
            const double vs=std::sqrt(2*p_.a_stop_mps2*std::max(0.0,end_s-t.points[k].s_m));
            t.points[k].v_mps=std::min(cruise,vs);
            t.points[k].a_mps2=vs<cruise?-p_.a_stop_mps2:0.0;
        }
        t.points.back().v_mps=0;
    }
    return t;
}

}  // namespace planning
