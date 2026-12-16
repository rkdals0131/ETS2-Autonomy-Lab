/// 검증 수준: 구성요소 시험
#include "control/acc_mpc.hpp"
#include "control/lcc_mpc.hpp"
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numeric>
#include <string>

namespace {
// Release only. Keep input generation, output checks and XML writing outside the timed call.
template<class Step, class Check>
void measure(Step step, Check check) {
#ifndef LATENCY_RELEASE
    GTEST_SKIP() << "The control latency budget applies to Release builds";
#endif
    using Clock = std::chrono::steady_clock;
    constexpr int warmup = 20;
    std::array<double, 200> times{};
    int nonfinite = 0;
    for (int i = 0; i < warmup; ++i) step();
    for (double& ms : times) {
        const auto start = Clock::now();
        const auto& output = step();
        ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (!check(output)) ++nonfinite;
    }
    std::sort(times.begin(), times.end());
    const double mean = std::accumulate(times.begin(), times.end(), 0.0) / times.size();
    const auto percentile = [&](double p) {
        return times[static_cast<std::size_t>(std::ceil(p * times.size())) - 1];
    };
    const double p99 = percentile(.99);
    testing::Test::RecordProperty("p50_ms", std::to_string(percentile(.50)));
    testing::Test::RecordProperty("p99_ms", std::to_string(p99));
    testing::Test::RecordProperty("max_ms", std::to_string(times.back()));
    testing::Test::RecordProperty("mean_ms", std::to_string(mean));
    testing::Test::RecordProperty("nonfinite_count", nonfinite);
    EXPECT_EQ(nonfinite, 0);
    EXPECT_LE(p99, 5.0);
    EXPECT_LE(mean, 2.0);
}
}  // namespace

/// 앞차 추종 중 ACC 제어 연산 시간
/// [단위 시험](../../../../docs/requirements.md#req-ets-ctrl-latency)
TEST(ControlLatency, AccFollow) {
    AccMpc controller;
    AccMpc::Input input;
    input.enable = input.lead_valid = true;
    input.ego_speed_mps = 20;
    input.set_speed_mps = 25;
    input.lead_speed_mps = 19;
    input.lead_gap_m = 43;
    input.gear = 12;
    input.engine_rpm = 1200;
    // The 50 Hz node holds its previous output between 50 ms ACC solver ticks.
    double time = 0;
    measure([&]() -> const AccMpc::Output& {
        time += AccMpc::period_s;
        return controller.update(input, time);
    }, [](const AccMpc::Output& y) {
        EXPECT_EQ(y.mode, AccMpc::Follow);
        return y.status == AccMpc::Ok && std::isfinite(y.throttle) && std::isfinite(y.brake)
            && std::isfinite(y.a_des_mps2) && std::isfinite(y.mass_kg)
            && std::isfinite(y.mass_sigma_kg) && std::isfinite(y.brake_scale);
    });
}

/// 곡선 차로 추종 중 LCC 제어 연산 시간
/// [단위 시험](../../../../docs/requirements.md#req-ets-ctrl-latency)
TEST(ControlLatency, LccCurve) {
    LccMpc controller;
    LccMpc::Input input;
    input.enable = true;
    input.speed_mps = 20;
    input.wheelbase_m = 3.7;
    input.lateral_error_m = .05;
    input.curvature_preview.fill(1.0 / 400);
    measure([&]() -> const LccMpc::Output& { return controller.update(input); },
            [](const LccMpc::Output& y) {
        EXPECT_EQ(y.status, LccMpc::Mpc);
        const auto finite = [](double value) { return std::isfinite(value); };
        return y.status != LccMpc::BadInput && finite(y.wheel_angle_rad)
            && finite(y.wheel_rate_rad_s) && finite(y.predicted_dt_s)
            && std::all_of(y.predicted_offset_m.begin(), y.predicted_offset_m.end(), finite)
            && std::all_of(y.predicted_heading_rad.begin(), y.predicted_heading_rad.end(), finite);
    });
}
