/*
 * SPDX-License-Identifier: MIT
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file throw_catch.hpp
 * @brief Hand throw: release detection and the learned catch policy (pure logic)
 *        手投げ: リリース検出と学習済みの受け止め方策（純粋ロジック）
 *
 * ControlTask feeds one ThrowCycle per 400 Hz cycle.
 *  - THROW_READY (held in the hand, motors off): ReleaseDetector watches the specific force; a free
 *    fall below kReleaseFractionG of gravity for kReleaseCycles in a row is the release, counted only
 *    after the craft was seen supported (about 1 g), so an estimator that leaves the specific force at
 *    zero never reads as a release. `throw` is refused up front for such an estimator
 *    (throwReleaseObservable()).
 *  - THROW_CATCH: ThrowCatch builds the 28 observations of the PufferLib env (ocean/stampfly,
 *    stampfly.h sense() and the observation writer) from the firmware's data, runs PolicyNet once
 *    every kCyclesPerStep cycles (100 Hz) and holds its 4 motor duties (M1 FR, M2 RR, M3 RL, M4 FL)
 *    in between. done() turns true once the craft is level, slow and not falling for
 *    kDoneHoldSteps steps, or after kTimeoutSteps; the hold mode then takes over.
 * The observation follows the simulator exactly, including what it leaves out: the magnetometer
 * and the front ToF are fed as zeros (trained that way), the bottom ToF is the raw distance with
 * its validity and age, the optical flow is the counts summed over the 10 ms step, valid with
 * a good surface quality, a height and a tilt the sensor can see, and the barometer is relative
 * to the altitude at the release. The gyro and the accelerometer are the bias-corrected FRD values
 * of the estimator, averaged over the 4 cycles of a step like the simulator's 400 Hz samples.
 * A non-finite observation is fed as 0 and a non-finite action becomes the hover duty with the memory
 * cleared (runPolicy()), so a NaN can never become full duty on the motors.
 * Header-only and free of ESP-IDF, so the host test compiles it.
 *
 * ControlTask は 400 Hz の各周期に ThrowCycle を 1 つ与える。
 *  - THROW_READY（手の中、モータ停止）: ReleaseDetector が比力を見る。重力の kReleaseFractionG 未満の自由落下が
 *    kReleaseCycles 回続けばリリース。数えるのは機体が支えられている（約 1 g）のを見た後だけなので、比力を
 *    ゼロのままにする推定器をリリースと読むことはない。そのような推定器では `throw` を最初から拒否する
 *    （throwReleaseObservable()）。
 *  - THROW_CATCH: ThrowCatch は PufferLib の環境（ocean/stampfly、stampfly.h の sense() と観測の書き込み）の
 *    28 個の観測をファームのデータから作り、kCyclesPerStep 周期に 1 回（100 Hz）PolicyNet を実行し、間は
 *    その 4 つのモータデューティ（M1 FR, M2 RR, M3 RL, M4 FL）を保つ。機体が水平で遅く落下していない状態が
 *    kDoneHoldSteps ステップ続くか、kTimeoutSteps を過ぎると done() が true になり、保持モードが引き継ぐ。
 * 観測はシミュレータに正確に従い、省くものも同じ: 地磁気と前方 ToF はゼロを与える（そう学習した）。下向き ToF は
 * 生の距離と有効・経過時間。オプティカルフローは 10 ms のステップで足したカウントで、面の品質が良くセンサが見える
 * 高さと傾きのときに有効。気圧はリリース時の高度からの相対値。ジャイロと加速度は推定器のバイアス補正済み FRD 値を、
 * シミュレータの 400 Hz サンプルと同じくステップの 4 周期で平均する。
 * 有限でない観測は 0 として与え、有限でない行動は記憶を消してホバーのデューティにする（runPolicy()）ので、
 * NaN がモータの最大デューティになることはない。
 * ヘッダのみで ESP-IDF に依存しないので、ホストのテストがコンパイルできる。
 */

#pragma once

#include <cmath>
#include <cstdint>

#include "policy_net.hpp"

namespace sf {

/// Constants of the throw (all match the PufferLib env unless noted).
/// 手投げの定数（注記が無ければすべて PufferLib の環境と一致）。
struct ThrowConfig {
    static constexpr float kGravity           = 9.81f;    ///< [m/s^2] the env's g / 環境の g
    static constexpr float kReleaseFractionG  = 0.3f;     ///< free fall below this fraction of g / これ未満の比力で自由落下
    static constexpr int   kReleaseCycles     = 20;       ///< 50 ms at 400 Hz / 400 Hz で 50 ms
    static constexpr float kHeldFractionG     = 0.5f;     ///< |specific force| above this fraction of g = supported (firmware choice) / これ以上の比力で支えられている（ファームの選択）
    static constexpr int   kCyclesPerStep     = 4;        ///< 400 Hz -> 100 Hz policy / 方策は 100 Hz
    static constexpr float kHoverDuty         = 0.65f;    ///< action 0 = this duty (HOVER_DUTY) / 行動 0 = このデューティ
    static constexpr float kTargetHeightM     = 0.8f;     ///< height command fed to the policy [m] / 方策に与える高さ指令
    static constexpr float kFlowMinHeightM    = 0.08f;    ///< FLOW_MIN_HEIGHT / フローが見える最低高さ
    static constexpr float kFlowMinUp         = 0.7f;     ///< body z . world z for a valid flow (~45 deg) / フロー有効の傾き
    static constexpr uint8_t kFlowMinQuality  = 10;       ///< PMW3901 squal the estimator also requires / 推定器と同じ品質下限
    static constexpr float kDoneUp            = 0.95f;    ///< level: body z . world z above this (~18 deg) / 水平の判定
    static constexpr float kDoneRateRadS      = 1.0f;     ///< still: |angular rate| below this / 回転が止まった判定
    static constexpr float kDoneVerticalMS    = 0.5f;     ///< not falling: |vertical speed| below this / 落下していない判定
    static constexpr int   kDoneHoldSteps     = 10;       ///< 100 ms of all three (firmware choice) / 3 条件が 100 ms（ファームの選択）
    static constexpr int   kTimeoutSteps      = 300;      ///< 3 s: hand over even if not level (firmware choice) / 3 s で引き継ぐ
    // Observation scales of the env's writer / 環境の観測の尺度
    static constexpr float kGyroScale    = 4.0f;    ///< o[0..2] = rad/s / 4
    static constexpr float kTofScale     = 2.0f;    ///< o[6] = m / 2
    static constexpr float kAgeScale     = 10.0f;   ///< o[8] = s * 10
    static constexpr float kFlowScale    = 20.0f;   ///< o[11..12] = counts / 20
    static constexpr float kVbatOffset   = 3.7f;    ///< o[18] = (V - 3.7) / 0.5
    static constexpr float kVbatScale    = 0.5f;
};

/// One 400 Hz cycle of firmware data, in the firmware's own frames (body FRD, world NED).
/// ファームのデータの 400 Hz の 1 周期分（機体 FRD・世界 NED の座標系のまま）。
struct ThrowCycle {
    float    angular_rate[3];    ///< [rad/s] bias-corrected, FRD / バイアス補正済み
    float    specific_force[3];  ///< [m/s^2] bias-corrected, FRD (at rest: 0, 0, -g) / 静止で (0, 0, -g)
    float    up;                 ///< body z . world z from the attitude estimate (1 = level) / 姿勢推定の傾き
    float    vertical_down;      ///< [m/s] NED vertical velocity estimate / 鉛直速度の推定
    float    height;             ///< [m] height estimate above the floor / 床からの高さの推定
    float    tof_distance;       ///< [m] bottom ToF raw distance / 下向き ToF の生距離
    bool     tof_valid;
    uint32_t tof_timestamp;      ///< [us] of that ToF sample / その ToF サンプルの時刻
    int16_t  flow_dx;            ///< [counts] latest PMW3901 read, FRD / 最新の読み
    int16_t  flow_dy;
    uint8_t  flow_squal;
    uint32_t flow_timestamp;     ///< [us] of that read (a change = a new read) / 変化 = 新しい読み
    float    baro_altitude;      ///< [m] absolute pressure altitude / 絶対気圧高度
    float    battery_voltage;    ///< [V]
    uint32_t now_us;
};

/// True when the estimator reports a specific force a free-fall detector can use: on the floor or in the
/// hand the accelerometer reads about 1 g. An estimator that leaves the field at zero (the complementary
/// filter) would read as a permanent free fall and start the motors in the hand.
/// 推定器が自由落下の検出に使える比力を出しているとき true: 床の上や手の中では加速度計は約 1 g を読む。
/// この欄をゼロのままにする推定器（相補フィルタ）は常に自由落下と読め、手の中でモータを回してしまう。
/// @design detailed_design.md §3.1 — THROW_READY release (hand throw not yet in the table)   [--]
inline bool throwReleaseObservable(const float specific_force[3])
{
    const float* f = specific_force;
    const float magnitude = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    return magnitude >= ThrowConfig::kHeldFractionG * ThrowConfig::kGravity;
}

/// Free-fall detector for THROW_READY. It counts free fall only after it has seen the craft supported
/// (throwReleaseObservable()), so a specific force stuck at zero never reads as a release.
/// THROW_READY の自由落下検出器。機体が支えられている（throwReleaseObservable()）のを見てから自由落下を
/// 数えるので、ゼロのまま動かない比力をリリースと読むことはない。
class ReleaseDetector {
public:
    void reset()
    {
        cycles_ = 0;
        supported_seen_ = false;
    }

    /// Feed one cycle; true once the release is detected. / 1 周期与える。リリース検出で true。
    bool update(const ThrowCycle& cycle)
    {
        const float* f = cycle.specific_force;
        const float magnitude = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
        const float limit = ThrowConfig::kReleaseFractionG * ThrowConfig::kGravity;
        supported_seen_ = supported_seen_ || throwReleaseObservable(f);
        // A NaN magnitude fails the comparison, so it breaks the count like a supported cycle.
        // NaN の大きさは比較が偽になるので、支えられた周期と同じく数を途切れさせる。
        cycles_ = (supported_seen_ && magnitude < limit) ? cycles_ + 1 : 0;
        return cycles_ >= ThrowConfig::kReleaseCycles;
    }

private:
    int  cycles_ = 0;
    bool supported_seen_ = false;   ///< the craft was seen held or resting / 保持・静止を見た
};

/// The catch: observation, policy and duties, from the release to the hand-over.
/// 受け止め: リリースから引き継ぎまでの観測・方策・デューティ。
class ThrowCatch {
public:
    explicit ThrowCatch(const float* weights) : net_(weights) {}

    /// Start at the release: clear the memory, take the barometer reference, motors off.
    /// リリースで開始: 記憶を消し、気圧の基準を取り、モータは停止。
    void begin(const ThrowCycle& cycle)
    {
        net_.reset();
        baro_reference_ = cycle.baro_altitude;
        last_flow_timestamp_ = cycle.flow_timestamp;
        clearStep();
        for (float& duty : duties_) {
            duty = 0.0f;
        }
        cycle_in_step_ = 0;
        steps_ = 0;
        non_finite_steps_ = 0;
        done_steps_ = 0;
        done_ = false;
    }

    /// Feed one 400 Hz cycle; `duties` gets the motor duties to apply now (0..1).
    /// 400 Hz の 1 周期を与える。`duties` に今かけるモータデューティ（0..1）が入る。
    void update(const ThrowCycle& cycle, float* duties)
    {
        accumulate(cycle);
        if (++cycle_in_step_ >= ThrowConfig::kCyclesPerStep) {
            runPolicy(cycle);
            judgeDone(cycle);
            clearStep();
            cycle_in_step_ = 0;
        }
        for (int i = 0; i < PolicyShape::kActions; ++i) {
            duties[i] = duties_[i];
        }
    }

    /// Level and still for kDoneHoldSteps, or the time limit. / 水平で静止が続いた、または制限時間。
    bool done() const { return done_; }

    /// Policy steps since begin() (for logs and tests). / begin() からの方策ステップ数。
    int steps() const { return steps_; }

    /// Steps since begin() whose action was not finite (hover duty, memory cleared; for logs and tests).
    /// begin() から行動が有限でなかったステップ数（ホバーのデューティ、記憶を消去。ログ・テスト用）。
    int nonFiniteSteps() const { return non_finite_steps_; }

private:
    void clearStep()
    {
        for (int i = 0; i < 3; ++i) {
            gyro_sum_[i] = 0.0f;
            force_sum_[i] = 0.0f;
        }
        flow_sum_[0] = 0.0f;
        flow_sum_[1] = 0.0f;
    }

    /// Sum the IMU and every NEW flow read of this step. / このステップの IMU と新しいフローの読みを足す。
    void accumulate(const ThrowCycle& cycle)
    {
        for (int i = 0; i < 3; ++i) {
            gyro_sum_[i] += cycle.angular_rate[i];
            force_sum_[i] += cycle.specific_force[i];
        }
        if (cycle.flow_timestamp != last_flow_timestamp_) {
            last_flow_timestamp_ = cycle.flow_timestamp;
            flow_sum_[0] += static_cast<float>(cycle.flow_dx);
            flow_sum_[1] += static_cast<float>(cycle.flow_dy);
        }
    }

    /// The env's observation writer, from the firmware's data. / 環境の観測の書き込みを、ファームのデータから。
    void observe(const ThrowCycle& cycle, float* o) const
    {
        const float mean = 1.0f / static_cast<float>(ThrowConfig::kCyclesPerStep);
        for (int i = 0; i < 3; ++i) {
            o[i] = gyro_sum_[i] * mean / ThrowConfig::kGyroScale;
            o[3 + i] = force_sum_[i] * mean / ThrowConfig::kGravity;
        }
        const float age_s = static_cast<float>(cycle.now_us - cycle.tof_timestamp) * 1e-6f;
        o[6] = cycle.tof_valid ? cycle.tof_distance / ThrowConfig::kTofScale : 0.0f;
        o[7] = cycle.tof_valid ? 1.0f : 0.0f;
        o[8] = age_s * ThrowConfig::kAgeScale;
        const bool flow_valid = cycle.flow_squal >= ThrowConfig::kFlowMinQuality &&
                                cycle.height > ThrowConfig::kFlowMinHeightM &&
                                cycle.up > ThrowConfig::kFlowMinUp;
        o[11] = flow_valid ? flow_sum_[0] / ThrowConfig::kFlowScale : 0.0f;
        o[12] = flow_valid ? flow_sum_[1] / ThrowConfig::kFlowScale : 0.0f;
        o[13] = flow_valid ? 1.0f : 0.0f;
        o[14] = cycle.baro_altitude - baro_reference_;
        o[18] = (cycle.battery_voltage - ThrowConfig::kVbatOffset) / ThrowConfig::kVbatScale;
        for (int i = 0; i < PolicyShape::kActions; ++i) {
            o[19 + i] = dutyToAction(duties_[i]);
        }
        o[25] = ThrowConfig::kTargetHeightM;   // o[9], o[10], o[15..17], o[23], o[24], o[26], o[27] stay 0
    }

    /// One 100 Hz policy step. A non-finite observation (a NaN barometer, an IMU glitch) is fed as 0,
    /// the value the env writes for a missing reading, so it never enters the recurrent memory. A
    /// non-finite action (left over in spite of that) must not become a duty: fmin(1, NaN) is 1, i.e.
    /// full duty on every motor. The step then commands the hover duty (action 0, the policy's own
    /// neutral: zero would drop the craft, the previous duties may be saturated) and clears the memory,
    /// so the next step starts clean as at begin().
    /// 100 Hz の方策の 1 ステップ。有限でない観測（NaN の気圧、IMU の異常）は 0 として与える（環境が読み値の
    /// 無いときに書く値）ので、再帰の記憶に入らない。それでも有限でない行動が出たら、デューティにしてはならない:
    /// fmin(1, NaN) は 1、つまり全モータが最大デューティになる。そのステップはホバーのデューティ（行動 0、方策
    /// 自身の中立。0 なら機体を落とし、前のデューティは飽和しているかもしれない）を指令し、記憶を消して、次の
    /// ステップを begin() と同じくきれいな状態から始める。
    /// @design detailed_design.md §8 — non-finite numbers never reach the motors (hand throw)   [--]
    void runPolicy(const ThrowCycle& cycle)
    {
        float o[PolicyShape::kObservations] = {};
        observe(cycle, o);
        for (float& value : o) {
            value = std::isfinite(value) ? value : 0.0f;
        }
        float actions[PolicyShape::kActions];
        net_.step(o, actions);
        bool finite = true;
        for (const float action : actions) {
            finite = finite && std::isfinite(action);
        }
        if (!finite) {
            net_.reset();
            ++non_finite_steps_;
        }
        for (int i = 0; i < PolicyShape::kActions; ++i) {
            duties_[i] = finite ? actionToDuty(actions[i]) : ThrowConfig::kHoverDuty;
        }
        ++steps_;
    }

    void judgeDone(const ThrowCycle& cycle)
    {
        const float* w = cycle.angular_rate;
        const float rate = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
        const bool settled = cycle.up > ThrowConfig::kDoneUp && rate < ThrowConfig::kDoneRateRadS &&
                             std::fabs(cycle.vertical_down) < ThrowConfig::kDoneVerticalMS;
        done_steps_ = settled ? done_steps_ + 1 : 0;
        done_ = done_steps_ >= ThrowConfig::kDoneHoldSteps || steps_ >= ThrowConfig::kTimeoutSteps;
    }

    /// The env's action map: -1 -> 0, 0 -> hover duty, +1 -> 1. / 環境の行動の写像。
    static float actionToDuty(float action)
    {
        const float a = std::fmax(-1.0f, std::fmin(1.0f, action));
        const float hover = ThrowConfig::kHoverDuty;
        return a < 0.0f ? hover * (1.0f + a) : hover + (1.0f - hover) * a;
    }

    static float dutyToAction(float duty)
    {
        const float hover = ThrowConfig::kHoverDuty;
        return duty < hover ? duty / hover - 1.0f : (duty - hover) / (1.0f - hover);
    }

    PolicyNet net_;
    float    duties_[PolicyShape::kActions] = {};
    float    gyro_sum_[3] = {};
    float    force_sum_[3] = {};
    float    flow_sum_[2] = {};
    float    baro_reference_ = 0.0f;
    uint32_t last_flow_timestamp_ = 0;
    int      cycle_in_step_ = 0;
    int      steps_ = 0;
    int      non_finite_steps_ = 0;
    int      done_steps_ = 0;
    bool     done_ = false;
};

}  // namespace sf
