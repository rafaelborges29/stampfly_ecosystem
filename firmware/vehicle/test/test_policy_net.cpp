/*
 * SPDX-License-Identifier: MIT
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_policy_net.cpp
 * @brief Host test: sf::PolicyNet gives PufferLib's actions for the same observations
 *        ホストのテスト: sf::PolicyNet は同じ観測に対して PufferLib と同じ行動を出す
 *
 * golden/throw_policy.golden holds observations and mean actions recorded from PufferLib's own
 * forward pass (src/puffercpu.c) on 3 throw episodes with the exported checkpoint. Replaying the
 * observations through PolicyNet and the generated weights must reproduce every action, including
 * the recurrent memory carried between steps and its reset at each episode start.
 * golden/throw_policy.golden には、書き出したチェックポイントで 3 回の投げのエピソードを PufferLib 自身の
 * 順伝播（src/puffercpu.c）に通して記録した観測と行動の平均が入っている。観測を PolicyNet と生成した重みに
 * 通し直すと、ステップ間で持ち越す再帰の記憶とエピソード開始時のリセットを含め、全行動を再現できること。
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "policy_net.hpp"
#include "throw_policy_weights.hpp"

// Largest allowed |firmware - PufferLib| per action: same arithmetic order, so only libm's
// exp() may differ in the last bits.
// 行動ごとの |ファーム - PufferLib| の許容最大値: 演算順は同じなので、違いうるのは libm の exp() の末尾だけ。
static constexpr float kToleranceAction = 1e-4f;
static constexpr int kLineChars = 4096;

int main()
{
    printf("=== sf::PolicyNet vs PufferLib (golden/throw_policy.golden) ===\n");
    FILE* file = std::fopen("golden/throw_policy.golden", "r");
    if (file == nullptr) {
        printf("FAIL: cannot open golden/throw_policy.golden\n");
        return 1;
    }
    sf::PolicyNet net(sf::kThrowPolicyWeights);
    char line[kLineChars];
    int steps = 0, episodes = 0;
    float worst = 0.0f;
    while (std::fgets(line, sizeof(line), file) != nullptr) {
        if (line[0] == '#') {
            continue;
        }
        if (std::strncmp(line, "reset", 5) == 0) {
            net.reset();
            ++episodes;
            continue;
        }
        float obs[sf::PolicyShape::kObservations];
        float expected[sf::PolicyShape::kActions];
        char* cursor = line;
        for (float& value : obs) {
            value = std::strtof(cursor, &cursor);
        }
        cursor = std::strchr(cursor, '|') + 1;
        for (float& value : expected) {
            value = std::strtof(cursor, &cursor);
        }
        float actions[sf::PolicyShape::kActions];
        net.step(obs, actions);
        for (int a = 0; a < sf::PolicyShape::kActions; ++a) {
            worst = std::fmax(worst, std::fabs(actions[a] - expected[a]));
        }
        ++steps;
    }
    std::fclose(file);
    const bool pass = steps > 0 && worst <= kToleranceAction;
    printf("  episodes %d, steps %d, worst |diff| %.3g (tolerance %.0e)  %s\n",
           episodes, steps, worst, kToleranceAction, pass ? "PASS" : "FAIL");
    printf("\n=== Results: 1 run, %d passed, %d failed ===\n", pass ? 1 : 0, pass ? 0 : 1);
    return pass ? 0 : 1;
}
