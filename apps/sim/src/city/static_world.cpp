#include "city/static_world.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <xmmintrin.h>

namespace city {
namespace {
using Vec=StaticWorld::Vec;
constexpr float inf=std::numeric_limits<float>::infinity();
Vec sub(const Vec& a,const Vec& b) {return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}

// 평면 n x + offset >= 0 쪽만 남긴다.
template<class Points>
void clip(Points& points,double nx,double ny,double nz,double offset) {
    Points out;
    for(std::size_t i=0;i<points.size();++i) {
        const auto& a=points[i];const auto& b=points[(i+1)%points.size()];
        const double da=nx*a[0]+ny*a[1]+nz*a[2]+offset,db=nx*b[0]+ny*b[1]+nz*b[2]+offset;
        if(da>=0) out.push_back(a);
        if((da>=0)!=(db>=0)) {
            const double u=da/(da-db);
            out.push_back({a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),a[2]+u*(b[2]-a[2])});
        }
    }
    points.swap(out);
}
} // namespace

std::shared_ptr<const StaticWorld> StaticWorld::load(const std::string& file) {
    std::ifstream in(file,std::ios::binary);
    char magic[8];std::int32_t length=0;
    if(!in.read(magic,sizeof magic) || std::memcmp(magic,"ETS2OBJ1",sizeof magic) || !in.read(reinterpret_cast<char*>(&length),sizeof length) || length<=0)
        throw std::runtime_error("not a static object file: "+file);
    std::string text(std::size_t(length),'\0');
    in.read(text.data(),length);
    const auto header=nlohmann::json::parse(text);
    std::vector<Object> objects;
    for(const auto& o:header.at("objects")) {
        const auto layer=o.at("layer").get<std::string>();
        objects.push_back({o.at("source"),o.at("uid"),o.at("name"),layer=="proxy"?Layer::Proxy:layer=="porous"?Layer::Porous:Layer::Opaque,
                           o.at("solid"),o.at("dynamic"),o.at("first"),o.at("count")});
    }
    std::vector<float> triangles(header.at("triangles").get<std::size_t>()*9);
    if(!in.read(reinterpret_cast<char*>(triangles.data()),std::streamsize(triangles.size()*sizeof(float)))) throw std::runtime_error("static object file cut short: "+file);
    return std::make_shared<const StaticWorld>(header.at("origin").get<std::array<double,3>>(),std::move(objects),std::move(triangles));
}

std::shared_ptr<const StaticWorld> StaticWorld::shared(const std::string& file) {
    static std::mutex mutex;
    static std::map<std::filesystem::path,std::weak_ptr<const StaticWorld>> worlds;
    const auto key=std::filesystem::absolute(file).lexically_normal();
    std::lock_guard lock(mutex);
    std::erase_if(worlds,[](const auto& item){return item.second.expired();});
    if(const auto it=worlds.find(key);it!=worlds.end()) if(auto world=it->second.lock()) return world;
    auto world=load(file);
    worlds[key]=world;
    return world;
}

StaticWorld::StaticWorld(std::array<double,3> origin,std::vector<Object> objects,std::vector<float> triangles):origin_(origin),objects_(std::move(objects)) {
    std::vector<Tri> tris;
    tris.reserve(triangles.size()/9);
    for(std::uint32_t k=0;k<objects_.size();++k) for(std::uint32_t t=objects_[k].first;t<objects_[k].first+objects_[k].count;++t) {
        const float* v=triangles.data()+std::size_t(t)*9;
        const Vec a{v[0],v[1],v[2]},b{v[3],v[4],v[5]},c{v[6],v[7],v[8]};
        tris.push_back({a,sub(b,a),sub(c,a),k});
    }
    triangles_=tris.size();
    build(tris);
}

// 넓이 비용(SAH)을 16칸으로 어림해 둘로 나누기를 거듭하고, 두 층씩 접어 자식 넷인 노드로 만든다.
void StaticWorld::build(const std::vector<Tri>& tris) {
    if(tris.empty()) return;
    struct Bounds {
        Vec lo{inf,inf,inf},hi{-inf,-inf,-inf};
        void add(const Vec& p) {for(int k=0;k<3;++k) {lo[k]=std::min(lo[k],p[k]);hi[k]=std::max(hi[k],p[k]);}}
        void join(const Bounds& b) {for(int k=0;k<3;++k) {lo[k]=std::min(lo[k],b.lo[k]);hi[k]=std::max(hi[k],b.hi[k]);}}
        float area() const {
            const float x=hi[0]-lo[0],y=hi[1]-lo[1],z=hi[2]-lo[2];
            return x<0?0:x*y+y*z+z*x;
        }
    };
    struct Item {Bounds box;Vec centre;std::uint32_t tri;};
    std::vector<Item> items(tris.size());
    for(std::uint32_t i=0;i<tris.size();++i) {
        const auto& t=tris[i];
        auto& box=items[i].box;
        box.add(t.a);box.add({t.a[0]+t.e1[0],t.a[1]+t.e1[1],t.a[2]+t.e1[2]});box.add({t.a[0]+t.e2[0],t.a[1]+t.e2[1],t.a[2]+t.e2[2]});
        for(int k=0;k<3;++k) items[i].centre[k]=(box.lo[k]+box.hi[k])/2;
        items[i].tri=i;
    }
    const auto split=[&](std::uint32_t from,std::uint32_t to) {
        Bounds centres;
        for(auto i=from;i<to;++i) centres.add(items[i].centre);
        const auto count=to-from;
        constexpr int bins=16;
        float best=inf;int best_axis=-1,best_bin=0;
        for(int axis=0;axis<3;++axis) {
            const float width=centres.hi[axis]-centres.lo[axis];
            if(!(width>0)) continue;
            std::array<Bounds,bins> box;std::array<std::uint32_t,bins> n{};
            for(auto i=from;i<to;++i) {
                const int b=std::min(bins-1,int((items[i].centre[axis]-centres.lo[axis])/width*bins));
                box[b].join(items[i].box);++n[b];
            }
            std::array<float,bins> right{};Bounds acc;std::uint32_t m=0;
            for(int b=bins-1;b>0;--b) {acc.join(box[b]);m+=n[b];right[b]=acc.area()*float(m);}
            acc={};m=0;
            for(int b=0;b+1<bins;++b) {
                acc.join(box[b]);m+=n[b];
                const float cost=acc.area()*float(m)+right[b+1];
                if(m>0 && m<count && cost<best) {best=cost;best_axis=axis;best_bin=b;}
            }
        }
        if(best_axis<0) return from+count/2;
        const float lo=centres.lo[best_axis],width=centres.hi[best_axis]-lo;
        return std::uint32_t(std::partition(items.begin()+from,items.begin()+to,[&](const Item& q) {
            return std::min(bins-1,int((q.centre[best_axis]-lo)/width*bins))<=best_bin;
        })-items.begin());
    };
    struct Task {std::uint32_t node,from,to;};
    std::vector<Task> tasks{{0,0,std::uint32_t(items.size())}};
    nodes_.emplace_back();
    while(!tasks.empty()) {
        const auto [node,from,to]=tasks.back();tasks.pop_back();
        std::vector<std::array<std::uint32_t,2>> parts{{from,to}};
        for(int level=0;level<2;++level) {
            std::vector<std::array<std::uint32_t,2>> next;
            for(const auto& p:parts) {
                if(p[1]-p[0]<=4) {next.push_back(p);continue;}
                const auto middle=split(p[0],p[1]);
                next.push_back({p[0],middle});next.push_back({middle,p[1]});
            }
            parts.swap(next);
        }
        for(std::size_t c=0;c<4;++c) {
            Bounds box;std::int32_t child=0;
            if(c<parts.size()) {
                const auto [first,last]=parts[c];
                for(auto i=first;i<last;++i) box.join(items[i].box);
                if(last-first<=4) {
                    Pack pack{};
                    std::fill(std::begin(pack.object),std::end(pack.object),none);
                    for(auto i=first;i<last;++i) {
                        const auto& t=tris[items[i].tri];const auto j=i-first;
                        for(int k=0;k<3;++k) {pack.a[k][j]=t.a[k];pack.e1[k][j]=t.e1[k];pack.e2[k][j]=t.e2[k];}
                        pack.object[j]=t.object;
                    }
                    child=-std::int32_t(packs_.size())-1;
                    packs_.push_back(pack);
                } else {
                    child=std::int32_t(nodes_.size());
                    nodes_.emplace_back();
                    tasks.push_back({std::uint32_t(child),first,last});
                }
            }
            auto& n=nodes_[node];
            for(int k=0;k<3;++k) {n.lo[k][c]=box.lo[k];n.hi[k][c]=box.hi[k];}
            n.child[c]=child;
        }
    }
}

std::optional<StaticWorld::Hit> StaticWorld::cast(const Vec& origin,const Vec& direction,float far,bool through) const {
    if(nodes_.empty()) return std::nullopt;
    __m128 o[3],d[3],inverse[3];
    for(int k=0;k<3;++k) {
        o[k]=_mm_set1_ps(origin[k]);d[k]=_mm_set1_ps(direction[k]);
        // 0으로 나눈 무한대와 0의 곱은 NaN이 되어 상자 판정을 흐린다.
        inverse[k]=_mm_set1_ps(1/(std::abs(direction[k])<1e-12f?std::copysign(1e-12f,direction[k]):direction[k]));
    }
    const __m128 zero=_mm_setzero_ps(),one=_mm_set1_ps(1);
    float best=far;std::uint32_t hit=none;
    struct Entry {std::int32_t child;float at;};
    std::array<Entry,128> stack;std::size_t top=0;
    stack[top++]={0,0};
    while(top) {
        const auto [child,at]=stack[--top];
        if(at>=best) continue;
        if(child<0) {
            const auto& p=packs_[std::size_t(-child-1)];
            const __m128 e1x=_mm_load_ps(p.e1[0]),e1y=_mm_load_ps(p.e1[1]),e1z=_mm_load_ps(p.e1[2]);
            const __m128 e2x=_mm_load_ps(p.e2[0]),e2y=_mm_load_ps(p.e2[1]),e2z=_mm_load_ps(p.e2[2]);
            const auto cross4=[](__m128 a,__m128 b,__m128 c,__m128 e) {return _mm_sub_ps(_mm_mul_ps(a,b),_mm_mul_ps(c,e));};
            const auto dot4=[](__m128 ax,__m128 ay,__m128 az,__m128 bx,__m128 by,__m128 bz) {
                return _mm_add_ps(_mm_add_ps(_mm_mul_ps(ax,bx),_mm_mul_ps(ay,by)),_mm_mul_ps(az,bz));
            };
            const __m128 px=cross4(d[1],e2z,d[2],e2y),py=cross4(d[2],e2x,d[0],e2z),pz=cross4(d[0],e2y,d[1],e2x);
            const __m128 det=dot4(e1x,e1y,e1z,px,py,pz),scale=_mm_div_ps(one,det);
            const __m128 sx=_mm_sub_ps(o[0],_mm_load_ps(p.a[0])),sy=_mm_sub_ps(o[1],_mm_load_ps(p.a[1])),sz=_mm_sub_ps(o[2],_mm_load_ps(p.a[2]));
            const __m128 u=_mm_mul_ps(dot4(sx,sy,sz,px,py,pz),scale);
            const __m128 qx=cross4(sy,e1z,sz,e1y),qy=cross4(sz,e1x,sx,e1z),qz=cross4(sx,e1y,sy,e1x);
            const __m128 v=_mm_mul_ps(dot4(d[0],d[1],d[2],qx,qy,qz),scale);
            const __m128 t=_mm_mul_ps(dot4(e2x,e2y,e2z,qx,qy,qz),scale);
            // 퇴화한 삼각형과 나란한 면은 det가 0이라 비교가 모두 거짓이거나 범위 밖이다.
            __m128 in=_mm_and_ps(_mm_cmpge_ps(u,zero),_mm_cmpge_ps(v,zero));
            in=_mm_and_ps(in,_mm_cmple_ps(_mm_add_ps(u,v),one));
            in=_mm_and_ps(in,_mm_and_ps(_mm_cmpgt_ps(t,zero),_mm_cmplt_ps(t,_mm_set1_ps(best))));
            const int mask=_mm_movemask_ps(in);
            if(!mask) continue;
            alignas(16) float reach[4];_mm_store_ps(reach,t);
            for(int j=0;j<4;++j) {
                if(!(mask>>j&1) || p.object[j]==none || !(reach[j]<best)) continue;
                const auto layer=objects_[p.object[j]].layer;
                if(layer==Layer::Proxy || (through && layer==Layer::Porous)) continue;
                best=reach[j];hit=p.object[j];
            }
            continue;
        }
        const auto& n=nodes_[std::size_t(child)];
        __m128 from=zero,to=_mm_set1_ps(best);
        for(int k=0;k<3;++k) {
            const __m128 a=_mm_mul_ps(_mm_sub_ps(_mm_load_ps(n.lo[k]),o[k]),inverse[k]),b=_mm_mul_ps(_mm_sub_ps(_mm_load_ps(n.hi[k]),o[k]),inverse[k]);
            from=_mm_max_ps(from,_mm_min_ps(a,b));to=_mm_min_ps(to,_mm_max_ps(a,b));
        }
        const int mask=_mm_movemask_ps(_mm_cmple_ps(from,to));
        if(!mask) continue;
        alignas(16) float enter[4];_mm_store_ps(enter,from);
        // 가까운 자식이 맨 위에 오게 쌓는다.
        const std::size_t base=top;
        for(int c=0;c<4;++c) {
            if(!(mask>>c&1) || !(n.lo[0][c]<=n.hi[0][c])) continue;
            std::size_t i=top++;
            for(;i>base && stack[i-1].at<enter[c];--i) stack[i]=stack[i-1];
            stack[i]={n.child[c],enter[c]};
        }
    }
    if(hit==none) return std::nullopt;
    return Hit{best,hit};
}

int StaticWorld::touches(const Box& body,double z,double slope,double low,double high,bool moving) const {
    if(nodes_.empty()) return -1;
    const double c=std::cos(body.yaw),s=std::sin(body.yaw);
    const double cx=body.x-origin_[0],cy=body.y-origin_[1],z0=z-origin_[2]+low,z1=z-origin_[2]+high;
    const double hx=std::abs(c)*body.length/2+std::abs(s)*body.width/2,hy=std::abs(s)*body.length/2+std::abs(c)*body.width/2;
    const double rise=std::abs(slope)*body.length/2;
    std::array<std::int32_t,128> stack;std::size_t top=0;
    stack[top++]=0;
    std::vector<std::array<double,3>> points;
    while(top) {
        const auto child=stack[--top];
        if(child>=0) {
            const auto& n=nodes_[std::size_t(child)];
            for(int k=0;k<4;++k) {
                if(n.hi[0][k]<cx-hx || n.lo[0][k]>cx+hx || n.hi[1][k]<cy-hy || n.lo[1][k]>cy+hy || n.hi[2][k]<z0-rise || n.lo[2][k]>z1+rise) continue;
                stack[top++]=n.child[k];
            }
            continue;
        }
        const auto& p=packs_[std::size_t(-child-1)];
        for(int j=0;j<4 && p.object[j]!=none;++j) {
            const auto& o=objects_[p.object[j]];
            if(!o.solid || o.dynamic!=moving) continue;
            points.clear();
            for(int e=0;e<3;++e) {
                const auto at=[&](int k) {return double(p.a[k][j]+(e==1?p.e1[k][j]:e==2?p.e2[k][j]:0));};
                points.push_back({at(0)-cx,at(1)-cy,at(2)});
            }
            clip(points,-slope*c,-slope*s,1,-z0);
            if(!points.empty()) clip(points,slope*c,slope*s,-1,z1);
            if(!points.empty()) clip(points,c,s,0,body.length/2);
            if(!points.empty()) clip(points,-c,-s,0,body.length/2);
            if(!points.empty()) clip(points,-s,c,0,body.width/2);
            if(!points.empty()) clip(points,s,-c,0,body.width/2);
            if(!points.empty()) return int(p.object[j]);
        }
    }
    return -1;
}

} // namespace city
