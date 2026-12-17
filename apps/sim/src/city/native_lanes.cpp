#include "city/live_map.hpp"
#include <coreclr_delegates.h>
#include <hostfxr.h>
#include <windows.h>
#include <filesystem>
#include <numbers>
#include <map>
#include <mutex>
#include <stdexcept>

namespace city {
namespace {
using Json=nlohmann::json;

// 프로세스 안에 저장소의 .NET 10을 불러온다. 엔진은 읽기 전용 함수 주소만 공유하며
// 지도 제공기와 차로·교차로의 갱신 상태는 각 슬롯이 소유한다.
struct Provider {
    enum class Kind:int { Null, Boolean, Integer, Number, Text, Pair, Triple, Array, Object, Error };
    using Put=Json* (*)(void*,Json*,const char*,Kind,int64_t,double,double,double,const char*);
    using Create=void* (CORECLR_DELEGATE_CALLTYPE *)(const char*,const char*,void*,Put);
    using Fork=void* (CORECLR_DELEGATE_CALLTYPE *)(void*,void*);
    using Update=int (CORECLR_DELEGATE_CALLTYPE *)(void*,double,double,double,double,double);
    using Destroy=void (CORECLR_DELEGATE_CALLTYPE *)(void*);
    Create create;
    Fork fork;
    Update update;
    Destroy destroy;

    Provider() {
        namespace fs=std::filesystem;
        const auto provider=fs::path(CITY_PROVIDER_DIR).lexically_normal();
        const auto runtime=provider/"map_lane_provider.runtimeconfig.json";
        const auto dll=provider/"map_lane_provider.dll";
        const auto dotnet=fs::path(CITY_DOTNET_ROOT).lexically_normal();
        const auto fxr=LoadLibraryW(fs::path(CITY_HOSTFXR).c_str());
        if(!fxr) throw std::runtime_error("지도 공급기에 필요한 hostfxr.dll을 열 수 없습니다.");
        struct Module {HMODULE module;~Module(){FreeLibrary(module);}} module{fxr};
        auto init=reinterpret_cast<hostfxr_initialize_for_runtime_config_fn>(GetProcAddress(fxr,"hostfxr_initialize_for_runtime_config"));
        auto get=reinterpret_cast<hostfxr_get_runtime_delegate_fn>(GetProcAddress(fxr,"hostfxr_get_runtime_delegate"));
        auto close=reinterpret_cast<hostfxr_close_fn>(GetProcAddress(fxr,"hostfxr_close"));
        if(!init || !get || !close) throw std::runtime_error("지도 공급기 호스트 버전을 확인해 주세요.");
        hostfxr_initialize_parameters params{sizeof(hostfxr_initialize_parameters),nullptr,dotnet.c_str()};
        hostfxr_handle context=nullptr;
        const int rc=init(runtime.c_str(),&params,&context);
        if(rc<0 || !context) throw std::runtime_error("지도 공급기 .NET 초기화 실패 "+std::to_string(rc));
        void* entry=nullptr;
        const int code=get(context,hdt_load_assembly_and_get_function_pointer,&entry);
        close(context);
        if(code || !entry) throw std::runtime_error("지도 공급기를 불러올 수 없습니다. "+std::to_string(code));
        auto load=reinterpret_cast<load_assembly_and_get_function_pointer_fn>(entry);
        const auto bind=[&](const wchar_t* name) {
            void* fn=nullptr;
            const int status=load(dll.c_str(),L"NativeFollow, map_lane_provider",name,UNMANAGEDCALLERSONLY_METHOD,nullptr,&fn);
            if(status || !fn) throw std::runtime_error("지도 함수 연결 실패 "+std::to_string(status));
            return fn;
        };
        create=reinterpret_cast<Create>(bind(L"Create"));
        fork=reinterpret_cast<Fork>(bind(L"Fork"));
        update=reinterpret_cast<Update>(bind(L"Update"));
        destroy=reinterpret_cast<Destroy>(bind(L"Destroy"));
    }
};

const Provider& provider() {
    static const Provider api;
    return api;
}

class NativeLanes final:public LiveMap {
    const std::string game_,route_;
    std::shared_ptr<const NativeLanes> initial_;
    void* handle_=nullptr;
    std::string error_;
    std::shared_ptr<planning::LaneFiles> files_=std::make_shared<planning::LaneFiles>();
    std::shared_ptr<Json> scene_;
    long long scene_version_=0;
    std::array<bool,3> dirty_{};
    long long limit_path_=0,span_path_=0;
    std::vector<SpeedLimitEvent> limits_;
    std::vector<junction_turn::Span> spans_;
    double start_=NAN;

    // .NET에서 받은 값은 문자열 문서로 만들지 않고 코어가 읽는 자료구조에 바로 쓴다.
    // 부모의 다음 형제 원소를 추가하기 전에 자식 방문이 끝난다.
    Json& root(const std::string& key) {
        if(key=="2") {++scene_version_;scene_=std::make_shared<Json>();return *scene_;}
        const auto dot=key.find('.');
        const auto i=size_t(std::stoi(key)+1);
        if(files_.use_count()>1) files_=std::make_shared<planning::LaneFiles>(*files_);
        dirty_.at(i)=true;
        auto& doc=files_->at(i).data;
        return dot==std::string::npos?doc:doc[key.substr(dot+1)];
    }

    static Json* put(void* target,Json* parent,const char* key,Provider::Kind kind,int64_t integer,
                     double x,double y,double z,const char* text) noexcept {
        auto& self=*static_cast<NativeLanes*>(target);
        if(!self.error_.empty()) return nullptr;
        try {
            using K=Provider::Kind;
            if(kind==K::Error) {self.error_=text;return nullptr;}
            Json& node=!parent?self.root(key):key?(*parent)[key]:parent->emplace_back();
            switch(kind) {
                case K::Null:node=nullptr;break;
                case K::Boolean:node=integer!=0;break;
                case K::Integer:node=integer;break;
                case K::Number:node=x;break;
                case K::Text:node=text;break;
                case K::Pair:node=Json::array({x,y});break;
                case K::Triple:node=Json::array({x,y,z});break;
                case K::Array:node=Json::array();break;
                case K::Object:node=Json::object();break;
                default:throw std::runtime_error("지원하지 않는 지도 값입니다.");
            }
            return &node;
        } catch(const std::exception& ex) {self.error_=ex.what();return nullptr;}
    }
    const planning::LaneFile& file(int side) const {return planning::lane_file(*files_,side);}
    void copy_state(const NativeLanes& src) {
        initial_=src.initial_;files_=src.files_;scene_=src.scene_;scene_version_=src.scene_version_;
        limit_path_=src.limit_path_;span_path_=src.span_path_;limits_=src.limits_;spans_=src.spans_;start_=src.start_;
        handle_=provider().fork(src.handle_,this);
        if(!handle_) throw std::runtime_error("지도 진행 상태 복제 실패 "+error_);
    }
    void advance(double x,double y,double z,double yaw,double t) {
        // 기존 오프라인 입력의 위치 4자리, 회전 8자리, 시간 3자리와 같은 정밀도.
        const auto round=[](double v,double scale){return std::nearbyint(v*scale)/scale;};
        const double heading=round((yaw*180/std::numbers::pi-90)/360,1e8)*2*std::numbers::pi;
        const int rc=provider().update(handle_,round(x,1e4),round(y,1e4),round(z,1e4),heading,round(t,1e3));
        if(rc || !error_.empty()) throw std::runtime_error("지도 공급기 갱신 실패 "+error_);
        for(size_t i=0;i<dirty_.size();++i) if(dirty_[i]) {
            auto& f=files_->at(i);
            dirty_[i]=false;
            f.lane.reset();
            if(!f.data.is_null() && !f.data.contains("no_lane")) f.lane=LanePath::of_data(f.data);
        }
    }
public:
    NativeLanes(const std::string& game,const std::string& route):game_(game),route_(route) {}
    NativeLanes(const NativeLanes& other):game_(other.game_),route_(other.route_) {copy_state(other);}
    NativeLanes& operator=(const NativeLanes&)=delete;
    ~NativeLanes() override {if(handle_) provider().destroy(handle_);}
    std::unique_ptr<LiveMap> fork() const override {return std::make_unique<NativeLanes>(*this);}
    void update(double x,double y,double z,double yaw,double t) override {
        if(handle_) return advance(x,y,z,yaw,t);
        // 같은 출발 자세의 지도 입력에는 교통이나 운전자 시드가 관여하지 않는다.
        // 첫 위치에서만 읽기 전용 관측을 공유하고 이후 차로 추적은 개별 실행한다.
        using Key=std::tuple<std::string,std::string,double,double,double,double,double>;
        static std::mutex mutex;
        static std::map<Key,std::weak_ptr<const NativeLanes>> starts;
        std::lock_guard lock(mutex);
        std::erase_if(starts,[](const auto& item){return item.second.expired();});
        auto& seed=starts[{game_,route_,x,y,z,yaw,t}];
        if(auto source=seed.lock()) {
            copy_state(*source);
            initial_=std::move(source);
            return;
        }
        handle_=provider().create(game_.c_str(),route_.c_str(),this,put);
        if(!handle_) throw std::runtime_error("지도 공급기 초기화 실패 "+error_);
        advance(x,y,z,yaw,t);
        initial_=std::make_shared<const NativeLanes>(*this);
        seed=initial_;
    }
    std::shared_ptr<const planning::LaneFiles> lanes() override {return files_;}
    std::unique_ptr<LanePath> load(int side) override {
        const auto& f=file(side);
        if(f.lane) return std::make_unique<LanePath>(*f.lane);
        if(!f.data.is_null()) return std::make_unique<LanePath>(LanePath::of_data(f.data));
        return {};
    }
    void extend(junction_turn::Turns& turns,LanePath& lane,int side) override {
        turns.extend_data(lane,file(side).data);
    }
    void limits(int side,long long id,std::vector<SpeedLimitEvent>& events,double& start) override {
        const auto& f=file(side);
        if(f.lane && f.lane->path_id==id) {
            limits_=speed_limit_events(f.data.at("events"));
            const auto& v=f.data.at("speed_limit_mps");
            start_=v.is_number() && v.get<double>()>=0?v.get<double>():NAN;
            limit_path_=id;
        }
        if(id==limit_path_) {events=limits_;start=start_;}
        else {events.clear();start=NAN;}
    }
    std::vector<junction_turn::Span> spans(int side,long long id) override {
        const auto& f=file(side);
        if(f.lane && f.lane->path_id==id) {
            spans_=junction_turn::span_events(f.data.at("events"));span_path_=id;
        }
        return span_path_==id?spans_:std::vector<junction_turn::Span>{};
    }
    junction_turn::Scene scene() override {
        return {scene_.get(),scene_version_};
    }
};
} // namespace

std::unique_ptr<LiveMap> native_lanes(const std::string& game,const std::string& route) {
    return std::make_unique<NativeLanes>(game,route);
}
} // namespace city
