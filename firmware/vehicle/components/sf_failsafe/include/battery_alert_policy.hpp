/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file battery_alert_policy.hpp
 * @brief When the failsafe raises the low-battery WARNING and EMERGENCY alerts (pure logic)
 *        フェイルセーフが電池の WARNING / EMERGENCY アラートを発報するタイミング（純粋ロジック）
 *
 * Level semantics, like COMM_LOST and TOF_SILENT: the StateManager acts on a battery EMERGENCY
 * only while airborne, so an alert consumed on the ground (or left over from an earlier flight)
 * must not be the only one. While the voltage stays below the critical threshold the EMERGENCY
 * is raised on entry into that region and then again every kEmergencyReraiseEveryNUpdates. After
 * leaving the region (recovery to the warning band, or a voltage that chatters around the
 * threshold) the next entry raises it again, but never closer than kEmergencyMinSpacingUpdates to
 * the previous one, so a chattering voltage cannot flood the depth-4 system_alert queue.
 * The WARNING is raised on entry into the band below the low threshold and re-raised every
 * kWarningReraiseEveryNUpdates; it is latched until the voltage rises clearly above the
 * threshold (kRecoveryHysteresisV).
 * Landing band (brownout guard): this board resets when the pack sags to about 3.1 V under load
 * (the flight computer is fed the pack voltage minus a diode drop), above the 3.0 V critical
 * threshold, so a falling pack browned out in the air before the EMERGENCY could land it (real
 * flight 2026-12-01). A voltage that stays below the landing threshold for
 * kLandSustainUpdates in a row counts as critical; a shorter dip (a flip, a hard climb) does not.
 * Below the critical threshold the EMERGENCY still comes at once. With the landing threshold equal
 * to the critical one (the 3-argument update()) the band does not exist.
 * A reading that is not a measurement (not finite, or at or below kMinValidVoltageV: no reading yet,
 * or a failed read of the power monitor) is no evidence either way: it raises nothing and breaks the
 * run below the landing threshold, so only 2 s of CONTINUOUS low readings count.
 * Pure function of the voltage sequence (no ESP-IDF, no topics): checked on the host in
 * test/test_battery_alert_policy.cpp. Failsafe::checkBattery() calls it and publishes the result.
 * COMM_LOST・TOF_SILENT と同じレベル意味論: StateManager は電池の EMERGENCY を空中でしか処理しない
 * ので、地上で消費された（または前の飛行から残った）アラートが唯一であってはならない。電圧が危険
 * 閾値を下回っている間、EMERGENCY はその領域へ入ったときに発報し、以後 kEmergencyReraiseEveryNUpdates
 * ごとに再発報する。領域を出た後（警告帯への回復、閾値まわりで電圧がばたつく場合）の次の突入でも
 * 再び発報するが、前回の発報から kEmergencyMinSpacingUpdates より近づけず、電圧のばたつきが深さ 4 の
 * system_alert キューを溢れさせないようにする。WARNING は低電圧閾値を下回る帯へ入ったときに発報し、
 * kWarningReraiseEveryNUpdates ごとに再発報する。電圧が閾値を明確に上回る（kRecoveryHysteresisV）まで
 * ラッチされる。
 * 着陸帯（ブラウンアウト対策）: この基板は負荷時にパック電圧が約 3.1 V まで下がるとリセットする（飛行
 * コンピュータにはパック電圧からダイオード降下を引いた電圧が来る）。これは危険閾値 3.0 V より上なので、
 * 下がっていくパックは EMERGENCY が着陸させる前に空中でブラウンアウトした（実飛行 2026-12-01）。
 * 着陸閾値を下回る状態が kLandSustainUpdates 回続いたら危険とみなす。それより短い低下（フリップ、
 * 強い上昇）はみなさない。危険閾値を下回れば EMERGENCY は従来どおり直ちに出る。着陸閾値が危険閾値と
 * 等しい場合（引数 3 つの update()）、帯は存在しない。
 * 測定値でない読み（有限でない、または kMinValidVoltageV 以下: まだ読み値が無い、電源モニタの読み取り失敗）は
 * どちらの証拠でもない: 何も発報せず、着陸閾値を下回る連続を途切れさせるので、「途切れなく」2 s 続いた低い読み
 * だけを数える。
 * 電圧列だけの純関数（ESP-IDF・トピック不要）で、test/test_battery_alert_policy.cpp でホスト検査する。
 * Failsafe::checkBattery() が呼び、結果を発行する。
 *
 * @design requirements.md §9 — low battery warning / emergency landing   [OK]
 * @design architecture.md §3 — R16 level semantics of failsafe alerts    [OK]
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace sf {

/// What Failsafe::checkBattery() must raise after one voltage sample.
/// 1 回の電圧サンプルの後に Failsafe::checkBattery() が発報すべきもの。
enum class BatteryAlertAction : uint8_t {
    None,        ///< nothing to raise / 発報なし
    Warning,     ///< raise LOW_BATTERY / WARNING
    Emergency,   ///< raise LOW_BATTERY / EMERGENCY
};

/// Decides the battery alerts from the 10 Hz voltage sequence.
/// 10 Hz の電圧列から電池アラートを決める。
class BatteryAlertPolicy {
public:
    /// The voltage must rise this far above the low threshold [V] before the warning latch clears.
    /// 警告のラッチが解けるために、電圧が低電圧閾値をこれだけ上回る必要がある [V]。
    static constexpr float kRecoveryHysteresisV = 0.1f;

    /// Re-raise period of a standing WARNING [updates]: 50 updates = about 5 s at the 10 Hz rate.
    /// A single in-flight warble is missed over motor noise, so it repeats.
    /// 継続中の WARNING の再発報周期 [更新回数]: 10 Hz で 50 回 = 約 5 s。飛行中の単発の
    /// 警告音はモータ騒音に埋もれるので繰り返す。
    static constexpr uint8_t kWarningReraiseEveryNUpdates = 50;

    /// Re-raise period of a standing EMERGENCY [updates]: 50 updates = about 5 s.
    /// 継続中の EMERGENCY の再発報周期 [更新回数]: 50 回 = 約 5 s。
    static constexpr uint8_t kEmergencyReraiseEveryNUpdates = 50;

    /// Shortest spacing between two EMERGENCY alerts [updates]: 20 updates = 2 s. Bounds the rate
    /// when the voltage chatters around the critical threshold (the system_alert queue holds 4).
    /// 2 つの EMERGENCY の最短間隔 [更新回数]: 20 回 = 2 s。電圧が危険閾値まわりでばたつくときの
    /// 発報の頻度を抑える（system_alert キューは 4 件）。
    static constexpr uint8_t kEmergencyMinSpacingUpdates = 20;

    /// Samples in a row below the landing threshold that count as critical [updates]: 20 updates
    /// = 2 s at the 10 Hz rate. Long enough to ignore the sag of a flip or a hard climb, short
    /// enough to land from 0.5 m (about 2 s at 0.3 m/s) before the brownout voltage.
    /// 着陸閾値を下回る連続サンプル数で、危険とみなすもの [更新回数]: 20 回 = 10 Hz で 2 s。
    /// フリップや強い上昇の電圧低下を無視できる長さで、ブラウンアウト電圧の前に 0.5 m から着陸できる
    /// （0.3 m/s で約 2 s）短さ。
    static constexpr uint8_t kLandSustainUpdates = 20;

    /// A reading at or below this voltage [V] is not a measurement: no reading yet (boot) or a failed
    /// read (the power task publishes 0).
    /// この電圧 [V] 以下の読みは測定値でない: まだ読み値が無い（起動直後）か、読み取りの失敗（電源タスクは 0 を出す）。
    static constexpr float kMinValidVoltageV = 0.1f;

    /// True when `voltage` is a measurement (finite and above kMinValidVoltageV).
    /// `voltage` が測定値（有限で kMinValidVoltageV より大きい）なら true。
    static bool isMeasurement(float voltage)
    {
        return std::isfinite(voltage) && voltage > kMinValidVoltageV;
    }

    /// Feed one voltage sample [V] (call at the failsafe rate, 10 Hz) with the thresholds [V],
    /// without a landing band.
    /// 電圧サンプル [V] を 1 つ与える（フェイルセーフの周期 10 Hz で呼ぶ）。閾値 [V] も渡す。着陸帯なし。
    BatteryAlertAction update(float voltage, float low_threshold_v, float critical_threshold_v)
    {
        return update(voltage, low_threshold_v, critical_threshold_v, critical_threshold_v);
    }

    /// Feed one voltage sample [V] with the thresholds [V], including the landing band
    /// (critical_threshold_v <= land_threshold_v < low_threshold_v).
    /// 電圧サンプル [V] を 1 つ与える。着陸帯を含む（critical <= land < low）。
    BatteryAlertAction update(float voltage, float low_threshold_v, float critical_threshold_v,
                              float land_threshold_v)
    {
        if (updates_since_emergency_ < kEmergencyReraiseEveryNUpdates) {
            ++updates_since_emergency_;
        }
        // Not a measurement (NaN, a failed read): no evidence, and the run of low samples is broken.
        // A NaN would otherwise fail every comparison below and count as "below the threshold".
        // 測定値でない（NaN、読み取りの失敗）: 証拠なし。低いサンプルの連続も途切れる。NaN はそうしないと
        // 下の比較が全て偽になり「閾値より下」と数えられる。
        if (!isMeasurement(voltage)) {
            below_land_updates_ = 0;
            return BatteryAlertAction::None;
        }
        // Count the samples in a row below the landing threshold (saturating).
        // 着陸閾値を下回る連続サンプルを数える（飽和）。
        if (voltage >= land_threshold_v) {
            below_land_updates_ = 0;
        } else if (below_land_updates_ < kLandSustainUpdates) {
            ++below_land_updates_;
        }
        if (voltage < critical_threshold_v || below_land_updates_ >= kLandSustainUpdates) {
            return updateCritical();
        }
        emergency_raised_in_region_ = false;   // left the critical region / 危険領域を出た
        if (voltage < low_threshold_v) {
            return updateWarning();
        }
        if (voltage > low_threshold_v + kRecoveryHysteresisV) {
            warning_latched_        = false;
            warning_updates_since_  = 0;
        }
        return BatteryAlertAction::None;
    }

    /// True while the WARNING latch is set (for the host tests).
    /// WARNING のラッチが立っている間 true（ホスト試験用）。
    bool warningLatched() const { return warning_latched_; }

private:
    // Below the critical threshold: raise on entry (after the minimum spacing) and re-raise on the cadence.
    // 危険閾値の下: 突入時（最短間隔の後）に発報し、周期で再発報する。
    BatteryAlertAction updateCritical()
    {
        warning_latched_       = true;   // the warning band is below us too / 警告帯もこの下にある
        warning_updates_since_ = 0;
        const uint8_t required = emergency_raised_in_region_ ? kEmergencyReraiseEveryNUpdates
                                                             : kEmergencyMinSpacingUpdates;
        if (updates_since_emergency_ < required) {
            return BatteryAlertAction::None;
        }
        updates_since_emergency_    = 0;
        emergency_raised_in_region_ = true;
        return BatteryAlertAction::Emergency;
    }

    // In the band below the low threshold: raise on entry, re-raise on the cadence.
    // 低電圧閾値より下の帯: 突入時に発報し、周期で再発報する。
    BatteryAlertAction updateWarning()
    {
        if (!warning_latched_) {
            warning_latched_       = true;
            warning_updates_since_ = 0;
            return BatteryAlertAction::Warning;
        }
        if (++warning_updates_since_ >= kWarningReraiseEveryNUpdates) {
            warning_updates_since_ = 0;
            return BatteryAlertAction::Warning;
        }
        return BatteryAlertAction::None;
    }

    bool    warning_latched_            = false;   ///< WARNING raised, not yet recovered / WARNING 発報済み・未回復
    uint8_t warning_updates_since_      = 0;       ///< updates since the last WARNING / 前回の WARNING からの更新回数
    // Starts saturated so that the first entry raises at once.
    // 飽和した値から始め、最初の突入で直ちに発報する。
    uint8_t updates_since_emergency_    = kEmergencyReraiseEveryNUpdates;
    bool    emergency_raised_in_region_ = false;   ///< raised since entering the current critical region / 現在の危険領域に入ってから発報済み
    uint8_t below_land_updates_         = 0;       ///< samples in a row below the landing threshold / 着陸閾値を下回る連続サンプル数
};

}  // namespace sf
