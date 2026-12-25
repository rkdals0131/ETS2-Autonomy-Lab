#include "control/rig_path.hpp"
#include "control/virtual_eps.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>

namespace control {
namespace {
double wrap(double a) {return std::remainder(a,2*std::numbers::pi);}
}

struct RigPath::Problem {
    const RigPathSettings& set;
    const RigModel& rig;
    int n;                                    // states
    std::size_t count;                        // steps along the path
    double curvature_max,side_m;              // 1/m; between points along the bodies' sides
    double s0=0,ds=1;int back=0;              // road[back] is at s0
    std::vector<Road> road;
    std::vector<Wanted> wanted;
    std::vector<double> dt,input_weight;      // per node
    double end_speed=0;std::vector<double> over;
    std::vector<TrailerLink> links;
    std::vector<State> x;std::vector<double> u;
    std::vector<Square> gain;std::vector<double> step;

    const LanePath& in_lane;
    Problem(const RigPathSettings& settings,const Input& in,int states):set(settings),rig(in.rig),n(states),in_lane(*in.lane) {
        const auto& lane=*in.lane;
        for(int i=3;i<n;++i) links.push_back(rig.trailer_link(std::size_t(i-3)));
        const double v0=std::max(3.,in.speed);
        const bool given=std::isfinite(in.length_m);
        const double length=given?in.length_m:std::clamp(v0*set.horizon_s,set.horizon_min_m,set.horizon_max_m);
        count=std::size_t(given?std::max(double(set.nodes),std::ceil(length)):set.nodes);
        curvature_max=std::min(set.curvature_max,1/(rig.wheelbase_m/std::tan(set.wheel_limit_rad)+set.radius_room_m));
        const double rear=(in.trailer?rig.trailer_rear_behind_base_m():rig.rear_m)+2,front=rig.front_m+2;
        ds=length/double(count);s0=in.s;
        back=int(std::ceil(rear/ds));
        const int nodes=int(count),total=back+nodes+int(std::ceil(front/ds))+1;
        road.resize(std::size_t(total));wanted.resize(count+1);
        for(int i=0;i<total;++i) {
            const double s=s0+(i-back)*ds;
            const auto q=lane.local(s);
            auto w=in.wanted?in.wanted(s):Wanted{{},set.pull_m,lane.width/2,-lane.width/2};
            // Cover the space between side samples as well as the sampled corners.
            const double at=lane.provider_s(s);
            for(const auto& edge:lane.service_edges) if(at+rig.front_m/2>=edge.from && at-rig.front_m/2<=edge.to) {
                if(edge.left<lane.width/2) w.left=std::min(w.left,edge.left-rig.facility_margin_m);
                if(edge.right>-lane.width/2) w.right=std::max(w.right,edge.right+rig.facility_margin_m);
            }
            const double before=i?road[std::size_t(i-1)].heading:q.heading;
            road[std::size_t(i)]={q.x,q.y,before+wrap(q.heading-before),0,{std::min(w.left,w.tractor_left),w.left,std::min(w.lane_left,1e6)},
                                      {std::max(w.right,w.tractor_right),w.right,std::max(w.lane_right,-1e6)}};
            if(s<0) {road[std::size_t(i)].left={1e6,1e6,1e6};road[std::size_t(i)].right={-1e6,-1e6,-1e6};}
            if(i>=back && i-back<=nodes) wanted[std::size_t(i-back)]=w;
        }
        for(int i=0;i<total;++i) {
            const auto a=std::size_t(std::max(0,i-1)),b=std::size_t(std::min(total-1,i+1));
            road[std::size_t(i)].curvature=(road[b].heading-road[a].heading)/(double(b-a)*ds);
        }
        double tightest=0;
        for(const auto& r:road) tightest=std::max(tightest,std::abs(r.curvature));
        side_m=tightest>1./30?2:5;
        std::vector<double> speed(wanted.size());
        for(std::size_t k=0;k<speed.size();++k) {
            const double c=std::abs(lane_at(k).curvature),curve=c>1e-6?std::sqrt(set.lateral_mps2/c):1e3;
            speed[k]=std::min(curve,k?std::sqrt(speed[k-1]*speed[k-1]+2*set.acceleration_mps2*ds):v0);
        }
        for(std::size_t k=speed.size()-1;k-->0;) speed[k]=std::min(speed[k],std::sqrt(speed[k+1]*speed[k+1]+2*set.deceleration_mps2*ds));
        end_speed=speed.back();
        for(const double each:speed) {
            const double v=std::max(2.,each);
            const double steering=set.steering_share*VirtualEps::plant(v).rate*rig.front_per_unit/rig.wheelbase_m;
            const double jerk=v*v*v/set.jerk_mps3,rate=v/steering;
            dt.push_back(ds/v);input_weight.push_back((jerk*jerk+rate*rate)*dt.back());
        }
    }
    const Road& lane_at(std::size_t k) const {return road[std::size_t(back)+k];}

    // Per metre of lane at its curvature k.
    State rate(const State& q,double k,double input) const {
        State d(n);
        const double g=(1-k*q[0])/std::cos(q[1]);   // metres of path
        d[0]=g*std::sin(q[1]);d[1]=q[2]*g-k;d[2]=input;
        double v=1,w=q[2];                           // the pulling body's speed and yaw rate per metre of path
        for(int i=3;i<n;++i) {
            const auto& l=links[std::size_t(i-3)];
            const double c=std::cos(q[i]),s=std::sin(q[i]),next=(v*s-l.hitch_offset_m*w*c)/l.wheelbase_m;
            d[i]=(w-next)*g;
            v=v*c+l.hitch_offset_m*w*s;w=next;
        }
        return d;
    }
    State advance(std::size_t k,const State& q,double input) const {
        const double a=lane_at(k).curvature,b=lane_at(k+1).curvature;
        const State half=q+ds/2*rate(q,a,input);
        return q+ds*rate(half,(a+b)/2,input);
    }
    // visit(distance over the edge, gradient, 1/over, the own lane's edge) for the corners and sides of every body at
    // node k.
    template<class Visitor> void bodies(std::size_t k,const State& q,Visitor&& visit) const {
        const auto& r=lane_at(k);
        const double nx=-std::sin(r.heading),ny=std::cos(r.heading);
        double cx=r.x+nx*q[0],cy=r.y+ny*q[0],yaw=r.heading+q[1];
        std::array<std::array<double,2>,kMaxRigTrailers+1> pivot;
        pivot[0]={cx,cy};
        const auto points=[&](int link,double ahead,double half,double weight) {
            const double c=std::cos(yaw),s=std::sin(yaw);const std::size_t body=link>0;
            for(const double side:{half,-half}) {
                const double bx=cx+ahead*c-side*s,by=cy+ahead*s+side*c;
                double at=double(back)+double(k)+((bx-r.x)*ny-(by-r.y)*nx)/ds,d=0,mx=nx,my=ny,left=0,right=0,lane_left=0,lane_right=0;
                for(int i=0;i<3;++i) {
                    const double f=std::clamp(at,0.,double(road.size()-1)-1e-9);
                    const auto j=std::size_t(f);const double t=f-double(j);
                    const auto& a=road[j];const auto& b=road[j+1];
                    const double h=a.heading+t*(b.heading-a.heading),px=bx-a.x-t*(b.x-a.x),py=by-a.y-t*(b.y-a.y);
                    mx=-std::sin(h);my=std::cos(h);
                    d=px*mx+py*my;left=a.left[body]+t*(b.left[body]-a.left[body]);right=a.right[body]+t*(b.right[body]-a.right[body]);
                    lane_left=a.left[2]+t*(b.left[2]-a.left[2]);lane_right=a.right[2]+t*(b.right[2]-a.right[2]);
                    const double along=px*my-py*mx,curvature=a.curvature+t*(b.curvature-a.curvature);
                    at=f+along/std::max(.2,1-curvature*d)/ds;
                    if(std::abs(along)<.01) break;
                }
                const double sign=side>0?1:-1;
                const auto gradient=[&] {
                    State g=State::Zero(n);
                    const auto turn=[&](int i) {return mx*(pivot[std::size_t(i)][1]-by)+my*(bx-pivot[std::size_t(i)][0]);};
                    g[0]=sign*(mx*nx+my*ny);g[1]=sign*turn(0);
                    for(int i=1;i<=link;++i) g[2+i]=-sign*turn(i);
                    return g;
                };
                const bool fixed=!in_lane.service_edges.empty() && (side>0?left<in_lane.width/2:right>-in_lane.width/2);
                visit(side>0?d-left:right-d,gradient,fixed?1/set.tractor_over_m:weight,false);
                visit(side>0?d-lane_left:lane_right-d,gradient,1/set.beside_m,true);
            }
        };
        const double o=rig.rear_point_behind_base_m;
        for(const double ahead:{rig.front_m+o,o,o-rig.rear_m}) points(0,ahead,rig.half_width_m,1/set.tractor_over_m);
        for(int i=1;i<=n-3;++i) {
            const auto& l=links[std::size_t(i-1)];
            cx-=l.hitch_offset_m*std::cos(yaw);cy-=l.hitch_offset_m*std::sin(yaw);
            pivot[std::size_t(i)]={cx,cy};
            yaw-=q[2+i];
            const int parts=std::max(1,int(std::ceil((l.front_m+l.rear_m)/side_m)));
            for(int j=0;j<=parts;++j) points(i,l.front_m-(l.front_m+l.rear_m)*j/parts,l.half_width_m,1/set.trailer_over_m);
            cx-=l.wheelbase_m*std::cos(yaw);cy-=l.wheelbase_m*std::sin(yaw);
        }
    }
    // The last node's cost stands for the road after it.
    std::pair<State,State> end(const State& last) const {
        State weight=State::Zero(n),off=State::Zero(n);
        const auto& w=wanted.back();
        const double l=std::max(5.,end_speed),p=1/(w.pull_m*w.pull_m);
        weight[0]=p;weight[1]=p*l*l;weight[2]=p*l*l*l*l;
        off[0]=last[0]-w.line.offset;off[1]=last[1]-w.line.heading;off[2]=last[2]-lane_at(wanted.size()-1).curvature-w.line.curvature;
        return {weight,off};
    }
    double total(const std::vector<State>& xs,const std::vector<double>& us) {
        double sum=0;over.assign(xs.size(),-1e9);
        for(std::size_t k=0;k<xs.size();++k) {
            const auto& q=xs[k];
            if(!q.allFinite() || std::abs(q[1])>1.2) return std::numeric_limits<double>::infinity();
            const double off=(q[0]-wanted[k].line.offset)/wanted[k].pull_m,tight=std::max(0.,std::abs(q[2])-curvature_max)/set.curvature_over;
            sum+=dt[k]*(off*off+tight*tight);
            if(k<us.size()) sum+=input_weight[k]*us[k]*us[k];
            bodies(k,q,[&](double value,auto&&,double weight,bool own_lane) {
                if(!own_lane) over[k]=std::max(over[k],value);
                const double h=std::max(0.,value+set.margin_m)*weight;sum+=dt[k]*h*h;
            });
        }
        const auto [weight,off]=end(xs.back());
        return sum+off.cwiseProduct(weight).dot(off);
    }
    // One Riccati pass about x, u: gain and step.
    bool backward() {
        gain.resize(count);step.resize(count);
        State v=State::Zero(n);Square P=Square::Zero(n,n);
        const auto stage=[&](std::size_t k) {
            const auto& q=x[k];
            const double pull=dt[k]/(wanted[k].pull_m*wanted[k].pull_m);
            v[0]+=pull*(q[0]-wanted[k].line.offset);P(0,0)+=pull;
            if(const double c=std::abs(q[2])-curvature_max;c>0) {
                const double w=dt[k]/(set.curvature_over*set.curvature_over);
                v[2]+=w*std::copysign(c,q[2]);P(2,2)+=w;
            }
            bodies(k,q,[&](double value,auto&& gradient,double weight,bool) {
                const double h=value+set.margin_m;
                if(h<=0) return;
                const State g=gradient();
                const double w=dt[k]*weight*weight;
                v+=w*h*g;P+=w*g*g.transpose();
            });
        };
        {
            const auto [weight,off]=end(x.back());
            v+=weight.cwiseProduct(off);P+=Square(weight.asDiagonal());
        }
        stage(count);
        constexpr double h=1e-6;
        for(std::size_t k=count;k-->0;) {
            Square A(n,n);
            for(int i=0;i<n;++i) {
                State a=x[k],b=x[k];a[i]+=h;b[i]-=h;
                A.col(i)=(advance(k,a,u[k])-advance(k,b,u[k]))/(2*h);
            }
            const State B=(advance(k,x[k],u[k]+h)-advance(k,x[k],u[k]-h))/(2*h);
            const State PB=P*B;
            const double quu=input_weight[k]+B.dot(PB),qu=input_weight[k]*u[k]+B.dot(v);
            if(!(quu>0) || !std::isfinite(quu)) return false;
            const State qux=A.transpose()*PB;
            step[k]=-qu/quu;gain[k]=(-qux/quu).transpose();
            v=(A.transpose()*v+qux*step[k]).eval();
            const Square next=A.transpose()*P*A-qux*qux.transpose()/quu;
            P=(next+next.transpose())/2;
            stage(k);
        }
        return true;
    }
    void roll(double a,std::vector<State>& xs,std::vector<double>& us) const {
        xs.resize(x.size());us.resize(u.size());xs[0]=x[0];
        for(std::size_t k=0;k<u.size();++k) {
            us[k]=u[k]+a*step[k]+(gain[k]*(xs[k]-x[k]))(0);
            xs[k+1]=advance(k,xs[k],us[k]);
        }
    }
    // Drives from x0 along the last path where it covers the road, else along the wanted line.
    void guess(const State& x0,const Path* last) {
        x.resize(count+1);u.resize(count);x[0]=x0;
        constexpr double l=8;
        for(std::size_t k=0;k<count;++k) {
            const auto& line=wanted[k].line;
            double e=line.offset,p=line.heading,q=lane_at(k).curvature+line.curvature,forward=0;
            if(last) if(const double f=(s0+double(k)*ds-last->s0)/last->ds;f>=0 && f<double(last->u.size()-1)) {
                const auto i=std::size_t(f);
                const State z=last->x[i]+(f-double(i))*(last->x[i+1]-last->x[i]);
                e=z[0];p=z[1];q=z[2];forward=last->u[i];
            }
            u[k]=forward+std::clamp((e-x[k][0])/(l*l*l)+3*(p-x[k][1])/(l*l)+3*(q-x[k][2])/l,-.03,.03);
            x[k+1]=advance(k,x[k],u[k]);
        }
    }
    bool solve() {
        double cost=total(x,u);
        if(!std::isfinite(cost)) return false;
        std::vector<State> xs;std::vector<double> us;
        for(int i=0;i<set.iterations;++i) {
            if(!backward()) return false;
            double next=cost;
            for(double a=1;a>.02;a*=.4) {
                roll(a,xs,us);next=total(xs,us);
                if(next<cost) break;
            }
            if(!(next<cost)) break;
            x.swap(xs);u.swap(us);
            const bool converged=cost-next<set.converged*cost;
            cost=next;
            if(converged) break;
        }
        total(x,u);
        return true;
    }
};

// The last path's point beside the truck.
bool RigPath::carried(const LanePath::Local& here,const Input& in,State& x0) const {
    const double c=std::cos(here.heading),s=std::sin(here.heading);
    const auto& world=path_.world;
    for(std::size_t k=0;k+1<world.size();++k) {
        const auto& a=world[k];const auto& b=world[k+1];
        const double fa=(a.x-here.x)*c+(a.y-here.y)*s,fb=(b.x-here.x)*c+(b.y-here.y)*s;
        if(!(fa<=0 && fb>0) || std::hypot(a.x-here.x,a.y-here.y)>20) continue;
        const double t=-fa/(fb-fa),x=a.x+t*(b.x-a.x),y=a.y+t*(b.y-a.y);
        const double offset=(y-here.y)*c-(x-here.x)*s,heading=wrap(a.yaw+t*wrap(b.yaw-a.yaw)-here.heading);
        if(std::abs(offset-in.offset)>settings_.restart_m || std::abs(heading-in.heading)>settings_.restart_rad) return false;
        x0[0]=offset;x0[1]=heading;x0[2]=a.curvature+t*(b.curvature-a.curvature);
        return true;
    }
    return false;
}

bool RigPath::update(const Input& in) {
    const auto& lane=*in.lane;
    const int n=in.trailer?3+int(in.rig.trailer_count()):3;
    State x0=State::Zero(n);
    x0[0]=in.offset;x0[1]=in.heading;x0[2]=in.curvature;
    if(n>3) x0[3]=in.hitch;
    for(int i=4;i<n;++i) if(const double angle=in.following[std::size_t(i-4)];std::isfinite(angle)) x0[i]=angle;
    if(!x0.allFinite() || !std::isfinite(in.speed) || !std::isfinite(in.s)) return false;
    const bool on_path=carried(lane.local(in.s),in,x0);
    const bool same_lane=lane.path_id==path_.path_id && lane.start_s==path_.start_s;
    Problem p(settings_,in,n);
    p.guess(x0,on_path && same_lane && path_.x.front().size()==n?&path_:nullptr);
    if(!p.solve()) return false;
    Path out;
    out.s0=p.s0;out.ds=p.ds;out.over=std::move(p.over);out.start_s=lane.start_s;out.path_id=lane.path_id;
    for(std::size_t k=0;k<p.x.size();++k) {
        const auto& r=p.lane_at(k);const auto& q=p.x[k];
        out.world.push_back({r.x-std::sin(r.heading)*q[0],r.y+std::cos(r.heading)*q[0],r.heading+q[1],q[2]});
    }
    out.x=std::move(p.x);out.u=std::move(p.u);
    path_=std::move(out);
    return true;
}

std::optional<RigPath::State> RigPath::state_at(double s,long long path_id,double start_s) const {
    if(path_.x.empty() || path_id!=path_.path_id || start_s!=path_.start_s || s<path_.s0-1 || s>end_s()) return std::nullopt;
    const double f=std::clamp((s-path_.s0)/path_.ds,0.,double(path_.x.size()-1));
    const auto i=std::min(std::size_t(f),path_.x.size()-2);
    return State(path_.x[i]+(f-double(i))*(path_.x[i+1]-path_.x[i]));
}

std::optional<RigPath::Reference> RigPath::at(double s,const LanePath& lane,double window_m) const {
    const auto q=state_at(s,lane.path_id,lane.start_s);
    if(!q) return std::nullopt;
    return Reference{(*q)[0],(*q)[1],(*q)[2]-lane.curvature(s,window_m)};
}

double RigPath::over_m(double from,double to) const {
    double most=-INFINITY;
    for(std::size_t k=0;k<path_.over.size();++k) if(const double s=path_.s0+double(k)*path_.ds;s>=from && s<=to) most=std::max(most,path_.over[k]);
    return most;
}

std::optional<double> RigPath::offset_at(double s,long long path_id,double start_s) const {
    const auto q=state_at(s,path_id,start_s);
    return q?std::optional((*q)[0]):std::nullopt;
}

} // namespace control
