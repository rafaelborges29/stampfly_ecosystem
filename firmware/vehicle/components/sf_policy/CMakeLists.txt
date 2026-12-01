# Learned flight policy: forward pass (header-only policy_net.hpp) and the generated weights.
# 学習済み飛行方策: 順伝播（ヘッダのみの policy_net.hpp）と生成した重み。
idf_component_register(
    SRCS "throw_policy_weights.cpp"
    INCLUDE_DIRS "include"
)
