// MPPI in drive_speed (control/mppi_drive.hpp, control/direct_control.hpp) and the planner's MPPI child
// (planner/mppi_child.hpp): the answer message both sides share, the fallback rules and the controls'
// application, with values worked out by hand.
#include "control/mppi_drive.hpp"
#include "planner/mppi_child.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <vector>

namespace {
nlohmann::json answer(const std::string& mode="drive") {
    return nlohmann::json::parse(R"({"kind":"answer","mode":")"+mode+R"(","stamp_ns":1000000000,"t":5.0,"solve_ms":31.5,"branch":"lane/go","lever":0,
        "controls":{"dt":0.1,"steer":[0.0,0.2,0.4],"accel":[0.5,-1.0,-9.0]}})");
}
mppi::Frame driving() {
    mppi::Frame f;
    f.drive=f.answer=f.planner_drive=f.child_alive=true;f.answer_age_s=.1;
    f.acc_run=f.acc_mpc=f.lcc=f.relative_steering=f.steering_feedback=true;
    return f;
}
} // namespace

TEST(MppiDrive,ControlsBetweenAndPastTheSteps) {
    std::string why;
    const auto a=mppi::answer_from(answer(),why);
    ASSERT_TRUE(a) << why;
    EXPECT_EQ(a->branch,"lane/go");EXPECT_EQ(a->stamp_ns,1000000000);EXPECT_DOUBLE_EQ(a->solve_ms,31.5);
    // 0.05 s: halfway from 0 to 0.2, slope 0.2/0.1 = 2 units/s, the first request.
    auto u=a->controls.at(.05);
    EXPECT_NEAR(u.steer,.1,1e-12);EXPECT_NEAR(u.rate,2,1e-12);EXPECT_DOUBLE_EQ(u.accel,.5);
    // 0.15 s: 0.2 + 0.5 * 0.2, the second request.
    u=a->controls.at(.15);
    EXPECT_NEAR(u.steer,.3,1e-12);EXPECT_DOUBLE_EQ(u.accel,-1.0);
    // Past the last step: the last steering held (rate 0), the last request.
    u=a->controls.at(.35);
    EXPECT_DOUBLE_EQ(u.steer,.4);EXPECT_DOUBLE_EQ(u.rate,0);EXPECT_DOUBLE_EQ(u.accel,-9.0);
    // The request within the full brake (8.1) and the style's ceiling; the steering within [-1, 1].
    EXPECT_DOUBLE_EQ(direct_accel(u,direct_brake_max_mps2,1.2),-8.1);
    EXPECT_DOUBLE_EQ(direct_accel({0,0,2.0},direct_brake_max_mps2,1.2),1.2);
    EXPECT_DOUBLE_EQ(direct_steer({1.3,0,0}),1.0);EXPECT_DOUBLE_EQ(direct_steer({-1.3,0,0}),-1.0);
}

TEST(MppiDrive,InvalidAnswers) {
    std::string why;
    auto m=answer();m["controls"]["steer"]=nlohmann::json::array({0.0});
    EXPECT_FALSE(mppi::answer_from(m,why));EXPECT_EQ(why,"invalid controls");
    m=answer();m["controls"]["dt"]=0;
    EXPECT_FALSE(mppi::answer_from(m,why));
    m=answer();m["controls"]["accel"]=nlohmann::json::array();
    EXPECT_FALSE(mppi::answer_from(m,why));
    m=answer();m.erase("controls");
    EXPECT_FALSE(mppi::answer_from(m,why));EXPECT_EQ(why,"no controls");
    m=answer();m.erase("stamp_ns");
    EXPECT_FALSE(mppi::answer_from(m,why));
    EXPECT_FALSE(mppi::answer_from(nlohmann::json::parse(R"({"kind":"child","state":"exited"})"),why));
}

TEST(MppiDrive,GateOrder) {
    const mppi::Settings s;   // 0.3 s
    using W=mppi::Why;
    EXPECT_EQ(mppi::gate(driving(),s),W::Drives);
    auto f=driving();f.answer_age_s=.3;EXPECT_EQ(mppi::gate(f,s),W::Drives);
    f.answer_age_s=.31;EXPECT_EQ(mppi::gate(f,s),W::Stale);
    f.answer_age_s=-1;EXPECT_EQ(mppi::gate(f,s),W::Stale);
    f.answer_age_s=NAN;EXPECT_EQ(mppi::gate(f,s),W::Stale);
    f=driving();f.drive=false;EXPECT_EQ(mppi::gate(f,s),W::Off);
    f=driving();f.child_alive=false;f.answer=false;EXPECT_EQ(mppi::gate(f,s),W::ChildExit);
    f=driving();f.invalid=true;EXPECT_EQ(mppi::gate(f,s),W::Invalid);
    f=driving();f.answer=false;EXPECT_EQ(mppi::gate(f,s),W::NoAnswer);
    f=driving();f.planner_drive=false;EXPECT_EQ(mppi::gate(f,s),W::NotDriveMode);
    f=driving();f.acc_run=false;EXPECT_EQ(mppi::gate(f,s),W::AccOff);
    f=driving();f.acc_mpc=false;EXPECT_EQ(mppi::gate(f,s),W::AccNotMpc);
    f=driving();f.acc_emergency=true;EXPECT_EQ(mppi::gate(f,s),W::AccEmergency);
    f=driving();f.lcc=false;EXPECT_EQ(mppi::gate(f,s),W::LccOff);
    f=driving();f.driver_steering=true;EXPECT_EQ(mppi::gate(f,s),W::DriverSteering);
    f=driving();f.relative_steering=false;EXPECT_EQ(mppi::gate(f,s),W::AbsoluteSteering);
    f=driving();f.steering_feedback=false;EXPECT_EQ(mppi::gate(f,s),W::NoSteeringFeedback);
    // A stale answer is reported before the driver's own takeover reasons.
    f=driving();f.answer_age_s=1;f.driver_steering=true;EXPECT_EQ(mppi::gate(f,s),W::Stale);
}

TEST(MppiDrive,StateFollowsTheMessages) {
    mppi::State st;
    st.receive(answer());
    ASSERT_TRUE(st.answer);EXPECT_TRUE(st.child_alive);EXPECT_FALSE(st.invalid);
    // A child that exits drops the answer in use.
    st.receive(nlohmann::json::parse(R"({"kind":"child","state":"exited","error":"pipe closed"})"));
    EXPECT_FALSE(st.answer);EXPECT_FALSE(st.child_alive);EXPECT_EQ(st.child_error,"pipe closed");
    st.receive(nlohmann::json::parse(R"({"kind":"child","state":"started"})"));
    EXPECT_TRUE(st.child_alive);EXPECT_FALSE(st.answer);
    // An answer that does not parse holds the fallback until a good one.
    auto bad=answer();bad["controls"]["steer"]=nlohmann::json::array({0.0,NAN});
    st.receive(answer());st.receive(bad);
    EXPECT_TRUE(st.invalid);EXPECT_TRUE(st.answer);
    st.receive(answer());EXPECT_FALSE(st.invalid);
    // The reason is said when it changes only.
    EXPECT_TRUE(st.changed(mppi::Why::Stale));EXPECT_FALSE(st.changed(mppi::Why::Stale));EXPECT_TRUE(st.changed(mppi::Why::Drives));
}

TEST(MppiDrive,ChildAnswerMessageReachesTheGate) {
    // The child's line (traj_policy.py mppi) as the planner publishes it, read back by drive_speed.
    const std::string line=R"({"traj":[[0.0,0,0,0,8]],"lever":-1,"branch":"left/go","solve_ms":28.4,"controls":{"dt":0.1,"steer":[0.1,0.1],"accel":[0.3]}})";
    const auto m=MppiChild::answer_message(line,2000000000,7.5,2020000000,2045000000,"drive");
    EXPECT_DOUBLE_EQ(m.at("solve_ms").get<double>(),25.0);EXPECT_DOUBLE_EQ(m.at("latency_ms").get<double>(),45.0);
    EXPECT_DOUBLE_EQ(m.at("child_ms").get<double>(),28.4);EXPECT_EQ(m.at("lever"),-1);
    mppi::State st;st.receive(m);
    ASSERT_TRUE(st.answer);EXPECT_EQ(st.answer->branch,"left/go");EXPECT_EQ(st.answer->mode,"drive");
    auto f=driving();f.answer_age_s=double(2100000000-st.answer->stamp_ns)/1e9;
    EXPECT_EQ(mppi::gate(f,{}),mppi::Why::Drives);
    // A line that is not JSON: an answer message with an error and no controls, which drive_speed rejects.
    const auto broken=MppiChild::answer_message("Traceback",0,0,0,0,"drive");
    EXPECT_TRUE(broken.contains("error"));
    st.receive(broken);EXPECT_TRUE(st.invalid);
}

#ifdef _WIN32
// A real child process (the environment's python): one answer per scene, then its exit is reported.
TEST(MppiChildProcess,AnswersThenReportsItsExit) {
    const auto dir=std::filesystem::temp_directory_path()/"mppi_child_test";
    std::filesystem::create_directories(dir);
    const auto script=dir/"one_answer.py";
    {
        std::ofstream out(script);
        out<<"import sys, json\nline = sys.stdin.readline()\nscene = json.loads(line)\n"
             "print(json.dumps({'branch': 'lane/go', 'controls': {'dt': 0.1, 'steer': [scene['t'], scene['t']], 'accel': [0.0]}}), flush=True)\n";
    }
    std::mutex m;std::condition_variable cv;std::vector<nlohmann::json> got;
    const auto steady=[] {return int64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());};
    {
        MppiChild child({"python "+LineProcess::quote(script.string()),(dir/"child.log").string(),"shadow",60},
                        [&](const nlohmann::json& j) {std::lock_guard l(m);got.push_back(j);cv.notify_all();},steady);
        child.offer({{"t",0.25}},steady());
        std::unique_lock l(m);
        ASSERT_TRUE(cv.wait_for(l,std::chrono::seconds(30),[&] {return got.size()>=2;}));
        l.unlock();
        child.offer({{"t",0.5}},steady());
        l.lock();
        ASSERT_TRUE(cv.wait_for(l,std::chrono::seconds(30),[&] {return got.size()>=3;}));
    }
    EXPECT_EQ(got[0].at("state"),"started");
    EXPECT_EQ(got[1].at("kind"),"answer");EXPECT_EQ(got[1].at("mode"),"shadow");
    EXPECT_DOUBLE_EQ(got[1].at("controls").at("steer")[0].get<double>(),.25);
    EXPECT_EQ(got[2].at("kind"),"child");EXPECT_EQ(got[2].at("state"),"exited");
}
#endif
