/// 검증 수준: 구성요소 시험
// The lane files behind a cache (control/lane_source.hpp): every read must give what parsing the
// file again gives (drive_speed before the cache parsed on every read), and an unchanged file is
// parsed once.
#include "control/lane_source.hpp"
#include "drive_speed/road_files.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <fstream>
#include <random>

namespace fs=std::filesystem;

namespace {
// A scratch directory per test.
struct Dir {
    fs::path path;
    explicit Dir(const char* name):path(fs::temp_directory_path()/("ets2_lane_source_"+std::string(name))) {fs::remove_all(path);fs::create_directories(path);}
    ~Dir() {std::error_code e;fs::remove_all(path,e);}
    std::string file(const char* name) const {return (path/name).string();}
};
// A provider file: points along x at y, from x0, n points 1.5 m apart.
void write_lane(const std::string& file,double y,int n,long long revision,double x0=0,double width=3.5,const char* frame="world") {
    std::ofstream out(file,std::ios::trunc);
    out<<"{\"frame_id\":\""<<frame<<"\",\"lane_width_m\":"<<width<<",\"path_id\":7,\"revision\":"<<revision<<",\"start_s\":"<<x0<<",\"points\":[";
    for(int i=0;i<n;++i) out<<(i?",":"")<<"["<<x0+1.5*i<<","<<y+.001*i*i/n<<"]";
    out<<"]}";
}
// Every field a fresh parse sets, compared exactly.
void expect_same(const LanePath& a,const LanePath& b) {
    ASSERT_EQ(a.points.size(),b.points.size());
    for(size_t i=0;i<a.points.size();++i) {ASSERT_EQ(a.points[i].x,b.points[i].x);ASSERT_EQ(a.points[i].y,b.points[i].y);ASSERT_EQ(a.points[i].s,b.points[i].s);}
    ASSERT_EQ(a.headings,b.headings);
    EXPECT_EQ(a.width,b.width);EXPECT_EQ(a.progress,b.progress);EXPECT_EQ(a.tracked,b.tracked);EXPECT_EQ(a.start_s,b.start_s);
    EXPECT_EQ(a.path_id,b.path_id);EXPECT_EQ(a.revision,b.revision);EXPECT_EQ(a.fit_half_m,b.fit_half_m);
}
std::string error_of(const std::string& file) {
    try {LanePath lane(file);} catch(const std::exception& e) {return e.what();}
    return "";
}
} // namespace

/// @brief 지도 갱신 도중에도 현재 주기는 기존 차로와 속도표를 함께 사용하고 다음 주기에서 명시적인 차로 소실을 반영한다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-fallback)
TEST(LaneSource,RoadFrameKeepsTheLaneUntilTheNextObservation) {
    Dir dir("road_frame");
    const auto file=dir.file("follow.json");
    std::ofstream(file)<<R"({"frame_id":"world","lane_width_m":4,"path_id":7,"points":[[0,0],[200,0]],"speed_limit_mps":18,"events":[{"type":"speed_limit","s":100,"limit_mps":12},{"type":"junction","s":80,"s_end":95}]})";
    drive_speed::RoadFiles map(file);
    auto lane=map.load(0);
    std::ofstream(file)<<R"({"frame_id":"world","no_lane":{"reason":"off_lane"}})";
    map.extend(*lane,0);
    std::vector<SpeedLimitEvent> events;double start=NAN;
    map.limits(0,7,events,start);
    ASSERT_EQ(events.size(),1u);EXPECT_EQ(events[0].limit_mps,12);EXPECT_EQ(start,18);
    ASSERT_EQ(map.spans(0,7).size(),1u);
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    do {
        map.begin_frame();
        if(!map.read(0)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while(std::chrono::steady_clock::now()<until);
    try {map.extend(*lane,0);FAIL()<<"explicit lane loss was not delivered";}
    catch(const std::runtime_error& e) {EXPECT_TRUE(is_no_lane_error(e.what()));}
    map.limits(0,8,events,start);
    EXPECT_TRUE(events.empty());EXPECT_TRUE(std::isnan(start));EXPECT_TRUE(map.spans(0,8).empty());
}

/// @brief 좌우 차로 파일 경로 선택
TEST(LaneSource,SideFileNames) {
    EXPECT_EQ(LaneSource("C:/lanes/follow.json").file(0),"C:/lanes/follow.json");
    EXPECT_EQ(LaneSource("C:/lanes/follow.json").file(-1),"C:/lanes/follow.left.json");
    EXPECT_EQ(LaneSource("C:/lanes/follow.json").file(1),"C:/lanes/follow.right.json");
    EXPECT_EQ(LaneSource("follow").file(1),"follow.right");
    EXPECT_EQ(LaneSource("").file(0),"");
}

/// @brief 변경되지 않은 차로를 한 번만 해석해도 새로 읽은 값과 일치
TEST(LaneSource,UnchangedFileIsParsedOnceAndReadsAsAFreshParse) {
    Dir dir("unchanged");
    const auto file=dir.file("follow.json");
    write_lane(file,0,400,3);
    LaneSource source(file);
    auto first=source.load(0);
    expect_same(*first,LanePath(file));
    first->track(30,.2);                                             // the caller's tracking stays its own
    for(int i=0;i<50;++i) expect_same(*source.load(0),LanePath(file));
    EXPECT_EQ(source.parses(),1u);
    EXPECT_GT(first->progress,0);
}

/// @brief 차로 버전 변경을 감지해 갱신
TEST(LaneSource,NewVersionsAreParsedAgain) {
    Dir dir("versions");
    const auto file=dir.file("follow.json");
    write_lane(file,0,400,3);
    LaneSource source(file);
    source.load(0);
    // A new revision with more points (another size).
    write_lane(file,0,420,4);
    expect_same(*source.load(0),LanePath(file));
    EXPECT_EQ(source.parses(),2u);
    // The same size but other content (the next revision) and a new time.
    const auto before=fs::last_write_time(file);
    write_lane(file,0,420,5);
    fs::last_write_time(file,before+std::chrono::seconds(1));
    expect_same(*source.load(0),LanePath(file));
    EXPECT_EQ(source.parses(),3u);
    // The limit: a version with the same time and size as the cached one is not seen.
    const auto cached=fs::last_write_time(file);
    write_lane(file,0,420,6);
    fs::last_write_time(file,cached);
    EXPECT_EQ(source.load(0)->revision,5);
    EXPECT_EQ(LanePath(file).revision,6);
}

/// @brief 이전 읽기 실패가 정상 파일의 복구를 막지 않음
TEST(LaneSource,FailuresAreNotKept) {
    Dir dir("failures");
    const auto file=dir.file("follow.json");
    LaneSource source(file);
    // No file (no lane on that side): nullptr, and load() fails as a parse does.
    EXPECT_EQ(source.read(-1),nullptr);
    try {source.load(0);FAIL();} catch(const std::exception& e) {EXPECT_EQ(std::string(e.what()),error_of(file));}
    // A file that does not parse, each read tries again.
    write_lane(source.file(-1),3.5,400,1,0,3.5,"map");
    EXPECT_EQ(source.read(-1),nullptr);EXPECT_EQ(source.read(-1),nullptr);
    EXPECT_EQ(source.parses(),4u);
    // Fixed: read; a version gone after a good one: nullptr again.
    write_lane(source.file(-1),3.5,400,2);
    expect_same(*source.read(-1),LanePath(source.file(-1)));
    fs::remove(source.file(-1));
    EXPECT_EQ(source.read(-1),nullptr);
    // The three files are cached apart.
    write_lane(file,0,400,1);write_lane(source.file(1),-3.5,300,1);
    const auto parses=source.parses();
    for(int i=0;i<5;++i) {source.read(0);source.read(1);}
    EXPECT_EQ(source.parses(),parses+2);
    EXPECT_EQ(source.read(1)->points.front().y,-3.5);
}

// drive_speed's use: reads interleaved with the provider replacing the files (written aside and
// moved over, at most every 0.5 s), or a side lane going away; every read equals a parse at that
// moment, and only a new version or a missing file is parsed.
/// @brief 반복 변경한 차로의 캐시와 매번 해석한 결과 비교
TEST(LaneSource,RandomRewritesReadAsParses) {
    Dir dir("random");
    const auto file=dir.file("follow.json");
    LaneSource source(file);
    std::mt19937 random(17);
    std::uniform_real_distribution<double> u(0,1);
    long long revision=0;
    const auto start=fs::file_time_type::clock::now();
    bool current[3]{};size_t expected=0;
    for(int i=0;i<300;++i) {
        const int side=int(u(random)*3)-1;
        if(u(random)<.2) {
            const auto staging=dir.file("staging.tmp");
            write_lane(staging,side*3.5,200+int(u(random)*50),++revision);
            fs::last_write_time(staging,start+revision*std::chrono::milliseconds(500));
            fs::rename(staging,source.file(side));
            current[side+1]=false;
        } else if(u(random)<.03) {
            std::error_code e;fs::remove(source.file(side),e);
            current[side+1]=false;
        }
        const auto got=source.read(side);
        std::unique_ptr<LanePath> parsed;
        try {parsed=std::make_unique<LanePath>(source.file(side));} catch(const std::exception&) {}
        ASSERT_EQ(bool(got),bool(parsed))<<i;
        if(got) expect_same(*got,*parsed);
        if(!current[side+1]) {++expected;current[side+1]=bool(got);}
    }
    EXPECT_EQ(source.parses(),expected);
    EXPECT_LT(expected,200u);
}

/// @brief 경로 연장 시 새 차로 버전 반영
TEST(LaneSource,ExtendReadsTheFile) {
    Dir dir("extend");
    const auto file=dir.file("follow.json");
    write_lane(file,0,100,1);
    LaneSource source(file);
    auto lane=source.load(0);
    // The provider's next revision continues the path from its end.
    {
        std::ofstream out(file,std::ios::trunc);
        out<<"{\"frame_id\":\"world\",\"lane_width_m\":3.5,\"path_id\":7,\"revision\":2,\"start_s\":0,\"points\":[";
        for(int i=0;i<120;++i) out<<(i?",":"")<<"["<<1.5*i<<","<<(i<100?.001*i*i/100:.001*99*99/100)<<"]";
        out<<"]}";
    }
    EXPECT_EQ(source.extend(*lane,0),20u);
    EXPECT_EQ(lane->revision,2);
}

/// @brief 사용 가능한 차로가 없을 때 원인과 거리 전달
TEST(LaneSource,ExplicitNoLaneRaisesReasonAndDistance) {
    Dir dir("no_lane");
    const auto file=dir.file("follow.json");
    {
        std::ofstream out(file,std::ios::trunc);
        out<<R"({"frame_id":"world","points":[],"end_reason":"no_lane","revision":1,"path_id":null,"start_s":null,"events":[],"no_lane":{"reason":"off_lane","distance_m":23.4,"truck":[-1217.35,10340.48],"detail":"outside"}})";
    }
    const auto err=error_of(file);
    EXPECT_EQ(err,"no lane: off_lane, 23.4 m");
    EXPECT_TRUE(is_no_lane_error(err));
    LaneSource source(file);
    EXPECT_EQ(source.read(0),nullptr);
}
