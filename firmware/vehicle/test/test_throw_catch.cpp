/*
 * SPDX-License-Identifier: MIT
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_throw_catch.cpp
 * @brief Host tests: hand-throw release detection and the catch sequence (throw_catch.hpp)
 *        ホストのテスト: 手投げのリリース検出と受け止めの手順（throw_catch.hpp）
 *
 * Release: held at 1 g nothing happens, a hard push (several g) is not a release, 50 ms of free fall
 * is. Catch: the policy runs once per 4 cycles and its duties are held in between, the first step
 * sees motors off (action -1), the done verdict needs 100 ms of level / still / not falling, and
 * the time limit hands over anyway. The policy arithmetic itself is test_policy_net's job.
 * リリース: 1 g で保持中は何も起きず、強い押し（数 g）はリリースでなく、50 ms の自由落下がリリース。受け止め:
 * 方策は 4 周期に 1 回動きその間はデューティを保つ。最初のステップはモータ停止（行動 -1）を見る。完了の判定は
 * 水平・静止・落下なしが 100 ms 続くこと。制限時間でも引き継ぐ。方策の演算そのものは test_policy_net が見る。
 */

#include <cmath>
#include <cstdio>

#include "throw_catch.hpp"
#include "throw_policy_weights.hpp"

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) \
    static void test_##name(); \
    static void run_##name() { \
        ++tests_run; \
        printf("  [TEST] %-52s ", #name); \
        try { test_##name(); ++tests_passed; printf("PASS\n"); } \
        catch (...) { ++tests_failed; } \
    } \
    static void test_##name()

#define ASSERT_TRUE(cond) \
    if (!(cond)) { printf("FAIL: %s:%d: %s\n", __FILE__, __LINE__, #cond); throw 1; }

using sf::ReleaseDetector;
using sf::ThrowCatch;
using sf::ThrowConfig;
using sf::ThrowCycle;

// A cycle with the given specific force on body z (FRD; -g = resting / held level).
// 機体 z の比力を与えた周期（FRD。-g = 静止・水平に保持）。
static ThrowCycle cycleWithForce(float force_z)
{
    ThrowCycle cycle{};
    cycle.specific_force[2] = force_z;
    cycle.up = 1.0f;
    cycle.height = 1.0f;
    cycle.battery_voltage = 3.8f;
    return cycle;
}

static int cyclesUntilRelease(ReleaseDetector& detector, float force_z, int max_cycles)
{
    const ThrowCycle cycle = cycleWithForce(force_z);
    for (int i = 0; i < max_cycles; ++i) {
        if (detector.update(cycle)) {
            return i + 1;
        }
    }
    return -1;
}

TEST(held_at_one_g_is_not_a_release)
{
    ReleaseDetector detector;
    ASSERT_TRUE(cyclesUntilRelease(detector, -ThrowConfig::kGravity, 4000) == -1);
}

TEST(hard_push_is_not_a_release)
{
    ReleaseDetector detector;
    ASSERT_TRUE(cyclesUntilRelease(detector, -4.0f * ThrowConfig::kGravity, 400) == -1);
}

TEST(free_fall_for_50_ms_is_the_release)
{
    ReleaseDetector detector;
    ASSERT_TRUE(cyclesUntilRelease(detector, -0.1f * ThrowConfig::kGravity, 400) ==
                ThrowConfig::kReleaseCycles);
}

TEST(short_drop_in_the_hand_restarts_the_count)
{
    ReleaseDetector detector;
    ASSERT_TRUE(cyclesUntilRelease(detector, 0.0f, ThrowConfig::kReleaseCycles - 1) == -1);
    ASSERT_TRUE(cyclesUntilRelease(detector, -ThrowConfig::kGravity, 1) == -1);
    ASSERT_TRUE(cyclesUntilRelease(detector, 0.0f, ThrowConfig::kReleaseCycles - 1) == -1);
}

TEST(policy_runs_every_fourth_cycle_and_holds_duties)
{
    ThrowCatch catcher(sf::kThrowPolicyWeights);
    const ThrowCycle cycle = cycleWithForce(0.0f);
    catcher.begin(cycle);
    float duties[4];
    for (int i = 0; i < ThrowConfig::kCyclesPerStep - 1; ++i) {
        catcher.update(cycle, duties);
        ASSERT_TRUE(catcher.steps() == 0);
        ASSERT_TRUE(duties[0] == 0.0f && duties[3] == 0.0f);   // motors still off / まだ停止
    }
    catcher.update(cycle, duties);
    ASSERT_TRUE(catcher.steps() == 1);
    float held[4];
    catcher.update(cycle, held);
    for (int i = 0; i < 4; ++i) {
        ASSERT_TRUE(duties[i] >= 0.0f && duties[i] <= 1.0f);
        ASSERT_TRUE(held[i] == duties[i]);
    }
}

TEST(free_fall_spin_does_not_finish_the_catch)
{
    ThrowCatch catcher(sf::kThrowPolicyWeights);
    ThrowCycle cycle = cycleWithForce(0.0f);
    cycle.angular_rate[0] = 5.0f;   // tumbling / 回転中
    cycle.vertical_down = 2.0f;     // falling / 落下中
    catcher.begin(cycle);
    float duties[4];
    for (int i = 0; i < 50 * ThrowConfig::kCyclesPerStep; ++i) {
        catcher.update(cycle, duties);
    }
    ASSERT_TRUE(!catcher.done());
}

TEST(level_and_still_for_100_ms_finishes_the_catch)
{
    ThrowCatch catcher(sf::kThrowPolicyWeights);
    const ThrowCycle cycle = cycleWithForce(-ThrowConfig::kGravity);
    catcher.begin(cycle);
    float duties[4];
    const int cycles = ThrowConfig::kDoneHoldSteps * ThrowConfig::kCyclesPerStep;
    for (int i = 0; i < cycles - 1; ++i) {
        catcher.update(cycle, duties);
    }
    ASSERT_TRUE(!catcher.done());
    catcher.update(cycle, duties);
    ASSERT_TRUE(catcher.done());
}

TEST(time_limit_hands_over_anyway)
{
    ThrowCatch catcher(sf::kThrowPolicyWeights);
    ThrowCycle cycle = cycleWithForce(0.0f);
    cycle.up = 0.0f;   // never level / 水平にならない
    catcher.begin(cycle);
    float duties[4];
    for (int i = 0; i < ThrowConfig::kTimeoutSteps * ThrowConfig::kCyclesPerStep; ++i) {
        catcher.update(cycle, duties);
    }
    ASSERT_TRUE(catcher.done());
    ASSERT_TRUE(catcher.steps() == ThrowConfig::kTimeoutSteps);
}

int main()
{
    printf("=== sf::ReleaseDetector / sf::ThrowCatch unit tests ===\n");
    run_held_at_one_g_is_not_a_release();
    run_hard_push_is_not_a_release();
    run_free_fall_for_50_ms_is_the_release();
    run_short_drop_in_the_hand_restarts_the_count();
    run_policy_runs_every_fourth_cycle_and_holds_duties();
    run_free_fall_spin_does_not_finish_the_catch();
    run_level_and_still_for_100_ms_finishes_the_catch();
    run_time_limit_hands_over_anyway();
    printf("\n=== Results: %d run, %d passed, %d failed ===\n", tests_run, tests_passed, tests_failed);
    return tests_failed == 0 ? 0 : 1;
}
