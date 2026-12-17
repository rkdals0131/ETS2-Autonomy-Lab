#include "city/vector_pool.hpp"
#include <algorithm>

#define CITY_API extern "C" __declspec(dllexport)

using city::Pool;

// 정책이 읽는 장면과 평가자가 읽는 원본 차량 상태는 별도 버퍼다.
struct Request {
    int32_t index,objects;
    double t,v,steer,previous_time;
    int32_t lever,intent,hybrid;
};
struct State {
    double t,distance,x,y,z,yaw,v,a,hitch,applied;
    int64_t path;
    int32_t collisions,red,emergencies,refinds,done;
    const char* end;
};

CITY_API Pool* city_vec_create(int slots,int threads) {
    if(slots<1 || threads<1) return nullptr;
    try {return new Pool(slots,slots==1?0:std::min(threads,slots));} catch(...) {return nullptr;}
}
CITY_API void city_vec_destroy(Pool* pool) {delete pool;}
CITY_API const char* city_vec_error(Pool* pool) {return pool->error.c_str();}

CITY_API int city_vec_configure(Pool* pool,int slot,int argc,const char* const* argv,int hybrid) {
    return city::call(pool,[&]{pool->configure(slot,argc,argv,hybrid!=0);});
}

CITY_API int city_vec_step(Pool* pool,Request* rows,int* count) {
    return city::call(pool,[&]{
        pool->step();
        *count=int(pool->waiting.size());
        for(int i=0;i<*count;++i) {
            const int j=pool->waiting[i];
            const auto& slot=pool->slots[j];
            const auto& s=slot.sim->requested()->data;
            const auto* last=slot.history.empty()?nullptr:&slot.history.back();
            rows[i]={j,int32_t(s.at("objects").size()),s.at("t"),s.at("ego").at("v"),s.at("ego").at("steer"),
                     slot.observation.previous_time(),last?last->lever:0,last?last->intent:0,slot.hybrid};
        }
    });
}

// 호출자가 고정한 텐서 버퍼에 직접 쓴다. 메모리에서 읽는 장면은 PlannerCore의 원본이다.
CITY_API int city_vec_pack(Pool* pool,int count,int width,float* dst,v3::Details* details) {
    return city::call(pool,[&]{
        static_assert(std::is_standard_layout_v<v3::Observation>);
        if(count!=int(pool->waiting.size()) || size_t(width)*sizeof(float)!=sizeof(v3::Observation))
            throw std::invalid_argument("V3 관측 버퍼 크기가 요청과 다릅니다.");
        pool->workers.run(pool->waiting.size(),[&](size_t i) {
            const auto& slot=pool->slots[pool->waiting[i]];
            auto* out=std::construct_at(reinterpret_cast<v3::Observation*>(dst+i*width));
            slot.observation.pack(slot.sim->requested()->data,*out,details[i]);
        });
    });
}

// 관측 대조 시험이나 명시적인 장면 덤프에만 사용한다. 배치 추론에서는 호출하지 않는다.
CITY_API int city_vec_scene(Pool* pool,int index,const char** data) {
    return city::call(pool,[&]{
        const auto& slot=pool->slots.at(index);
        if(!slot.sim || !slot.sim->requested()) throw std::logic_error("이 슬롯은 장면을 요청하지 않았습니다.");
        pool->diagnostic=slot.sim->requested()->data.dump();
        *data=pool->diagnostic.c_str();
    });
}

CITY_API int city_vec_submit(Pool* pool,int count,const float* trajectory,const float* controls,
                              const int32_t* levers,const uint8_t* all_zero,const int32_t* intent) {
    return city::call(pool,[&]{
        if(count!=int(pool->waiting.size())) throw std::invalid_argument("대기 중인 슬롯 수와 응답 수가 다릅니다.");
        pool->submit(trajectory,controls,levers,all_zero,intent);
    });
}

CITY_API int city_vec_state(Pool* pool,int slot,State* state) {
    return city::call(pool,[&]{
        const auto& s=pool->slots.at(slot);
        if(!s.sim) throw std::logic_error("아직 시작하지 않은 슬롯입니다.");
        const auto& m=s.sim->metrics();
        const auto e=s.sim->ego();
        const auto lat=s.sim->lateral_now();
        *state={s.sim->time(),m.distance_m,e.x,e.y,e.z,e.yaw,e.v,e.a,e.hitch,lat.applied,lat.path_id,
            m.collisions,m.red_violations,m.acc_emergencies,m.lateral.policy_refinds,s.finished,m.end_reason.c_str()};
    });
}

CITY_API int city_vec_snapshot_copy(Pool* pool,int source,int target) {
    return city::call(pool,[&]{
        if(source==target) throw std::invalid_argument("분기에는 별도의 대상 슬롯이 필요합니다.");
        auto& dst=pool->slots.at(target);
        city::Slot copy;
        copy.branch_from(pool->slots.at(source));
        dst=std::move(copy);
        std::erase(pool->waiting,target);
    });
}
