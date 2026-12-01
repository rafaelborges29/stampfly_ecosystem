/*
 * SPDX-License-Identifier: MIT
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file policy_net.hpp
 * @brief Forward pass of a learned flight policy (PufferLib MinGRU network, pure logic)
 *        学習済み飛行方策の順伝播（PufferLib の MinGRU ネットワーク、純粋ロジック）
 *
 * The network trained in PufferLib (ocean/stampfly, the throw-and-catch task): a linear encoder
 * (28 observations -> 64), two MinGRU layers with a residual highway, and a linear decoder
 * (64 -> 4 action means + 1 value, the value unused here). No biases, no input normalization.
 * The arithmetic mirrors PufferLib's CPU forward pass (src/puffercpu.c: linear(), mingru(),
 * forward_puffernet() with the mean action), so the same weights give the same actions; the
 * host test test/test_policy_net.cpp checks that against outputs recorded from puffercpu.c.
 * The recurrent state carries memory between 100 Hz steps and is cleared by reset() at the
 * start of each episode (the trainer clears it on every terminal).
 * Header-only and free of ESP-IDF so the host test compiles it directly.
 *
 * PufferLib（ocean/stampfly、投げて受け止めるタスク）で学習したネットワーク: 線形エンコーダ
 * （観測 28 -> 64）、残差ハイウェイ付きの MinGRU 2 層、線形デコーダ（64 -> 行動の平均 4 + 価値 1、
 * 価値はここでは使わない）。バイアスなし、入力の正規化なし。演算は PufferLib の CPU 順伝播
 * （src/puffercpu.c の linear()・mingru()・平均行動の forward_puffernet()）と同じなので、同じ重み
 * から同じ行動が出る。ホストのテスト test/test_policy_net.cpp が puffercpu.c で記録した出力と照合する。
 * 再帰状態は 100 Hz のステップ間の記憶で、各エピソードの開始時に reset() で消す（学習器は終端ごとに
 * 消す）。ヘッダのみで ESP-IDF に依存しないので、ホストのテストが直接コンパイルできる。
 */

#pragma once

#include <cmath>
#include <cstddef>

namespace sf {

/// Network shape of the trained policy. / 学習済み方策のネットワーク形状。
struct PolicyShape {
    static constexpr int kObservations = 28;   ///< inputs / 入力数
    static constexpr int kHidden       = 64;   ///< width of every hidden layer / 隠れ層の幅
    static constexpr int kLayers       = 2;    ///< MinGRU layers / MinGRU の層数
    static constexpr int kActions      = 4;    ///< motor commands / モータ指令の数
    static constexpr int kDecoderOut   = kActions + 1;   ///< actions + value / 行動 + 価値
    static constexpr int kGateRows     = 3 * kHidden;    ///< hidden, gate, highway per layer / 層ごと

    /// Floats in the checkpoint file, in PufferLib's order: encoder, decoder, logstd, MinGRU layers.
    /// With fp32 training every block is padded to 4 floats; all blocks here are multiples of 4.
    /// チェックポイントの float 数（PufferLib の順: エンコーダ・デコーダ・logstd・MinGRU 層）。
    /// fp32 学習では各ブロックを 4 float 境界に揃えるが、ここの各ブロックはすべて 4 の倍数。
    static constexpr size_t kEncoderFloats = static_cast<size_t>(kHidden) * kObservations;
    static constexpr size_t kDecoderFloats = static_cast<size_t>(kDecoderOut) * kHidden;
    static constexpr size_t kLogStdFloats  = kActions;
    static constexpr size_t kLayerFloats   = static_cast<size_t>(kGateRows) * kHidden;
    static constexpr size_t kTotalFloats   =
        kEncoderFloats + kDecoderFloats + kLogStdFloats + kLayers * kLayerFloats;
};

/// Runs the policy one 100 Hz step at a time. / 方策を 100 Hz で 1 ステップずつ実行する。
class PolicyNet {
public:
    /// `flat` is the checkpoint as written by PufferLib (PolicyShape::kTotalFloats floats).
    /// `flat` は PufferLib が書いたチェックポイント（PolicyShape::kTotalFloats 個の float）。
    explicit PolicyNet(const float* flat)
    {
        encoder_ = flat;
        decoder_ = encoder_ + PolicyShape::kEncoderFloats;
        const float* layer = decoder_ + PolicyShape::kDecoderFloats + PolicyShape::kLogStdFloats;
        for (int l = 0; l < PolicyShape::kLayers; ++l) {
            layers_[l] = layer + static_cast<size_t>(l) * PolicyShape::kLayerFloats;
        }
        reset();
    }

    /// Clear the recurrent memory (start of an episode). / 再帰の記憶を消す（エピソード開始）。
    void reset()
    {
        for (int l = 0; l < PolicyShape::kLayers; ++l) {
            for (int h = 0; h < PolicyShape::kHidden; ++h) {
                state_[l][h] = 0.0f;
            }
        }
    }

    /// One step: observations in, mean actions out (unclipped; the caller clips to [-1, 1]).
    /// 1 ステップ: 観測を入れ、行動の平均を出す（クリップ前。呼び出し側が [-1, 1] に切る）。
    void step(const float* observations, float* actions)
    {
        multiply(encoder_, observations, PolicyShape::kHidden, PolicyShape::kObservations, x_);
        for (int l = 0; l < PolicyShape::kLayers; ++l) {
            multiply(layers_[l], x_, PolicyShape::kGateRows, PolicyShape::kHidden, gates_);
            updateLayer(state_[l]);
        }
        multiply(decoder_, x_, PolicyShape::kActions, PolicyShape::kHidden, actions);
    }

private:
    /// out[rows] = W[rows x cols] * in[cols], W row major (PufferLib linear(), no bias).
    /// out[rows] = W[rows x cols] * in[cols]、W は行優先（PufferLib の linear()、バイアスなし）。
    static void multiply(const float* weights, const float* in, int rows, int cols, float* out)
    {
        for (int r = 0; r < rows; ++r) {
            const float* row = weights + static_cast<size_t>(r) * cols;
            float sum = 0.0f;
            for (int c = 0; c < cols; ++c) {
                sum += in[c] * row[c];
            }
            out[r] = sum;
        }
    }

    static float sigmoid(float v) { return 1.0f / (1.0f + std::exp(-v)); }

    /// MinGRU cell with highway (PufferLib mingru()): reads gates_ and x_, updates `state` and x_.
    /// ハイウェイ付き MinGRU セル（PufferLib の mingru()）: gates_ と x_ を読み、`state` と x_ を更新。
    void updateLayer(float* state)
    {
        const int hidden = PolicyShape::kHidden;
        for (int h = 0; h < hidden; ++h) {
            const float candidate = gates_[h];
            const float gate      = sigmoid(gates_[hidden + h]);
            const float highway   = sigmoid(gates_[2 * hidden + h]);
            const float proposal  = (candidate >= 0.0f) ? candidate + 0.5f : sigmoid(candidate);
            const float memory    = state[h] + gate * (proposal - state[h]);
            state[h] = memory;
            x_[h]    = highway * memory + (1.0f - highway) * x_[h];
        }
    }

    const float* encoder_ = nullptr;
    const float* decoder_ = nullptr;
    const float* layers_[PolicyShape::kLayers] = {};
    float state_[PolicyShape::kLayers][PolicyShape::kHidden] = {};   ///< recurrent memory / 再帰の記憶
    float x_[PolicyShape::kHidden] = {};                             ///< layer input/output / 層の入出力
    float gates_[PolicyShape::kGateRows] = {};                       ///< projection / 射影
};

}  // namespace sf
