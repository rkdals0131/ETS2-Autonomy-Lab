/// 검증 수준: 구성요소 시험
// The map provider's files whole for recordings (record/map_files.hpp, P1-10): the siblings' names, a
// version sent once with the file's bytes spliced in as they are, nothing for an unchanged or touched
// file, a new version after the provider's replace, a gone file said once, a half-written or broken
// file not sent (and sent once whole).
#include "record/map_files.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <thread>

namespace {
namespace fs=std::filesystem;
// The provider's replace: a temporary file moved over the target.
void replace(const fs::path& target,const std::string& text) {
    const auto staging=fs::path(target.string()+".tmp");
    {std::ofstream out(staging,std::ios::binary);out<<text;}
    fs::rename(staging,target);
}
// A new modification time for the same bytes (the file written again).
void touch(const fs::path& target) {
    fs::last_write_time(target,fs::last_write_time(target)+std::chrono::seconds(2));
}
struct Folder {
    fs::path path;
    Folder() {
        path=fs::temp_directory_path()/("ets2_map_files_test_"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(path);
    }
    ~Folder() {std::error_code e;fs::remove_all(path,e);}
};
} // namespace

/// @brief 지도 제공기에서 생성한 관련 차로 파일 경로 식별
TEST(MapFiles,SiblingsAreTheProvidersNames) {
    const auto all=map_files::sources("C:/x/gt-path/follow-lane.json");
    ASSERT_EQ(all.size(),5u);
    EXPECT_EQ(all[0].side,"main");EXPECT_EQ(all[0].path,"C:/x/gt-path/follow-lane.json");
    EXPECT_EQ(all[1].path,"C:/x/gt-path/follow-lane.left.json");EXPECT_EQ(all[2].path,"C:/x/gt-path/follow-lane.right.json");
    EXPECT_EQ(all[3].side,"route");EXPECT_EQ(all[3].path,"C:/x/gt-path/follow-lane.route.json");
    EXPECT_EQ(all[4].side,"scene");EXPECT_EQ(all[4].path,"C:/x/gt-path/follow-lane.scene.json");
    EXPECT_EQ(map_files::sources("a.b/lane",false,false).size(),3u);
    EXPECT_EQ(map_files::sibling("a.b/lane","left"),"a.b/lane.left.json");
}

/// @brief 저장된 바이트를 그대로 전송하고 같은 버전의 중복 발행 방지
TEST(MapFiles,SendsEachVersionOnceWithTheBytesAsWritten) {
    Folder folder;
    const auto file=folder.path/"follow-lane.json";
    map_files::Watch watch({"main",file.string()});
    // Not there yet: gone, said once.
    auto first=watch.poll();
    ASSERT_TRUE(first);
    auto j=nlohmann::json::parse(*first);
    EXPECT_EQ(j["side"],"main");EXPECT_EQ(j["exists"],false);EXPECT_TRUE(j["content"].is_null());EXPECT_EQ(j["version"],1);
    EXPECT_FALSE(watch.poll());
    // The provider writes it (its own spacing and number formats kept).
    const std::string v1=R"({"frame_id": "world", "path_id": 3, "revision": 1, "points": [[1.50, 2.0], [3.0, 4.25]], "end_reason": null})";
    replace(file,v1);
    const auto sent=watch.poll();
    ASSERT_TRUE(sent);
    j=nlohmann::json::parse(*sent);
    EXPECT_EQ(j["exists"],true);EXPECT_EQ(j["version"],2);EXPECT_EQ(j["file"],"follow-lane.json");EXPECT_EQ(j["size"],v1.size());
    EXPECT_EQ(j["content"]["path_id"],3);EXPECT_EQ(j["content"],nlohmann::json::parse(v1));
    EXPECT_NE(sent->find(",\"content\":"+v1+"}"),std::string::npos)<<*sent;   // spliced byte for byte
    EXPECT_EQ(j["mtime"].get<std::string>().size(),23u);                     // 2026-12-01T11:24:01.023
    // Unchanged, and the same bytes written again: nothing.
    EXPECT_FALSE(watch.poll());
    touch(file);
    EXPECT_FALSE(watch.poll());
    // The next revision.
    const std::string v2=R"({"frame_id": "world", "path_id": 3, "revision": 2, "points": [[1.5, 2.0], [3.0, 4.25], [5.0, 6.0]]})";
    replace(file,v2);
    const auto next=watch.poll();
    ASSERT_TRUE(next);
    EXPECT_EQ(nlohmann::json::parse(*next)["version"],3);EXPECT_EQ(nlohmann::json::parse(*next)["content"]["revision"],2);
    EXPECT_FALSE(watch.poll());
    // The side lane goes away: said once.
    fs::remove(file);
    const auto gone=watch.poll();
    ASSERT_TRUE(gone);EXPECT_EQ(nlohmann::json::parse(*gone)["exists"],false);EXPECT_EQ(nlohmann::json::parse(*gone)["version"],4);
    EXPECT_FALSE(watch.poll());
    // Back with the same content as before it went: a new version (the topic said it was gone).
    replace(file,v2);
    ASSERT_TRUE(watch.poll());
    EXPECT_EQ(watch.versions(),5u);
}

/// @brief 불완전한 파일은 건너뛰고 다음 정상 버전 전송
TEST(MapFiles,ABrokenFileIsNotSentAndItsNextVersionIs) {
    Folder folder;
    const auto file=folder.path/"follow-lane.scene.json";
    replace(file,R"({"items": [1, 2,)");
    map_files::Watch watch({"scene",file.string()});
    EXPECT_FALSE(watch.poll());EXPECT_EQ(watch.invalid,1u);
    EXPECT_FALSE(watch.poll());EXPECT_EQ(watch.invalid,1u);   // that version is not read again
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    replace(file,R"({"items": [1, 2, 3]})");
    const auto sent=watch.poll();
    ASSERT_TRUE(sent);
    const auto j=nlohmann::json::parse(*sent);
    EXPECT_EQ(j["side"],"scene");EXPECT_EQ(j["version"],1);EXPECT_EQ(j["content"]["items"].size(),3u);
}

/// @brief 다른 프로세스가 쓰기 위해 연 파일을 공유 모드로 읽기
TEST(MapFiles,ReadSharedReadsAFileHeldOpenByAWriter) {
    Folder folder;
    const auto file=folder.path/"follow-lane.route.json";
    std::ofstream writer(file,std::ios::binary);
    writer<<R"({"source": "game", "unavailable": "no route"})";writer.flush();
    std::string text;
    ASSERT_TRUE(map_files::read_shared(file.string(),text));
    EXPECT_EQ(text,R"({"source": "game", "unavailable": "no route"})");
    EXPECT_FALSE(map_files::read_shared((folder.path/"none.json").string(),text));
}
