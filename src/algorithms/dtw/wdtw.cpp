//
// Created by omarc on 17/07/2024.
//
#include "dtw.h"

float MLWF(const int i, const int j, const float g, const float w_max, const int m_c, const float length_ratio) {
    float adjusted_diff = static_cast<float>(std::abs(i - j));
    return w_max / (1 + expf(-g * ((adjusted_diff - m_c) / length_ratio)));
}

// Compute the mean quaternion for each joint
std::vector<Quaternion_> compute_mean_per_joint(const std::vector<Quaternion_ *> &data, int num_joints) {
    std::vector<Quaternion_> means(num_joints, Quaternion_());

    // Compute sums of each joint's quaternions
    int count = data.size();

    for (const auto &traj: data) {
        for (int i = 0; i < num_joints; ++i) {
            means[i] = means[i] + traj[i];
        }
    }

    // Compute the mean for each joint
    for (int i = 0; i < num_joints; ++i) {
        means[i] = means[i] / count;
    }

    return means;
}

// Normalize each quaternion by dividing by the mean quaternion of its joint
std::vector<Quaternion_ *> zscore(const std::vector<Quaternion_ *> &data) {
    std::vector<Quaternion_> means = compute_mean_per_joint(data, JOINT_COUNT);
    std::vector<Quaternion_> stdevs = compute_stdev(data, JOINT_COUNT, means);

    std::vector<Quaternion_ *> normalized_data;
    for (const auto &traj: data) {
        auto *normalized_traj = new Quaternion_[JOINT_COUNT];
        for (int i = 0; i < JOINT_COUNT; ++i) {
            normalized_traj[i] = (traj[i] - means[i]) / stdevs[i];
        }
        normalized_data.push_back(normalized_traj);
    }
    return normalized_data;
}

float *Dtw::wdtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                 std::function<float(const Vec3D *, const Vec3D *,
                                     const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);

    const int m_c = (n + m) / 2;
    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float cost = MLWF(i, j, g, w_max, m_c, ratio) *
                         func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().selected_joints);
            S[CURRENT_INDEX] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    return S;
}

float *Dtw::wdtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                 std::function<float(const Vec3D *, const Vec3D *,
                                     const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;
    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float cost = MLWF(i, j, g, w_max, m_c, ratio) *
                         func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().joint_weights);
            S[CURRENT_INDEX] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    return S;
}

float *Dtw::wdtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                 std::function<float(const Quaternion_ *, const Quaternion_ *,
                                     const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);

    const int m_c = (n + m) / 2;
    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float cost = MLWF(i, j, g, w_max, m_c, ratio) *
                         func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().selected_joints);
            S[CURRENT_INDEX] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    return S;
}

float *Dtw::wdtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                 std::function<float(const Quaternion_ *, const Quaternion_ *,
                                     const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;
    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float cost = MLWF(i, j, g, w_max, m_c, ratio) *
                         func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().joint_weights);
            S[CURRENT_INDEX] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    return S;
}

void derivative_transform(const std::vector<EulerAngles *> &trajectory) {
    for (size_t i = 1; i < trajectory.size() - 1; ++i) {
        for (size_t j = 0; j < JOINT_COUNT; ++j) {
            float dx = ((trajectory[i][j].roll - trajectory[i - 1][j].roll) +
                        ((trajectory[i + 1][j].roll - trajectory[i - 1][j].roll) / 2.0f)) / 2.0f;

            float dy = ((trajectory[i][j].pitch - trajectory[i - 1][j].pitch) +
                        ((trajectory[i + 1][j].pitch - trajectory[i - 1][j].pitch) / 2.0f)) / 2.0f;

            float dz = ((trajectory[i][j].yaw - trajectory[i - 1][j].yaw) +
                        ((trajectory[i + 1][j].yaw - trajectory[i - 1][j].yaw) / 2.0f)) / 2.0f;

            trajectory[i][j].roll = dx;
            trajectory[i][j].pitch = dy;
            trajectory[i][j].yaw = dz;
        }
    }
    // Copy first and last frames as is
    for (int i = 0; i < JOINT_COUNT; i++) {
        trajectory[0][i] = trajectory[1][i];
    }
    for (int i = 0; i < JOINT_COUNT; i++) {
        trajectory[trajectory.size() - 1][i] = trajectory[trajectory.size() - 2][i];
    }
}

void derivative_transform(const std::vector<Vec3D *> &trajectory) {
    for (size_t i = 1; i < trajectory.size() - 1; ++i) {
        for (size_t j = 0; j < JOINT_COUNT; ++j) {
            float dx = ((trajectory[i][j].x - trajectory[i - 1][j].x) +
                        ((trajectory[i + 1][j].x - trajectory[i - 1][j].x) / 2.0f)) / 2.0f;

            float dy = ((trajectory[i][j].y - trajectory[i - 1][j].y) +
                        ((trajectory[i + 1][j].y - trajectory[i - 1][j].y) / 2.0f)) / 2.0f;

            float dz = ((trajectory[i][j].z - trajectory[i - 1][j].z) +
                        ((trajectory[i + 1][j].z - trajectory[i - 1][j].z) / 2.0f)) / 2.0f;

            trajectory[i][j].x = dx;
            trajectory[i][j].y = dy;
            trajectory[i][j].z = dz;
        }
    }

    for (size_t i = 0; i < JOINT_COUNT; i++) {
        trajectory[0][i] = trajectory[1][i];
        trajectory[trajectory.size() - 1][i] = trajectory[trajectory.size() - 2][i];
    }
}


void derivative_transform(const std::vector<Quaternion_ *> &trajectory) {
    for (size_t i = 1; i < trajectory.size() - 1; ++i) {
        for (size_t j = 0; j < JOINT_COUNT; ++j) {
            float dw = ((trajectory[i][j].w - trajectory[i - 1][j].w) +
                        ((trajectory[i + 1][j].w - trajectory[i - 1][j].w) / 2.0f)) / 2.0f;

            float dx = ((trajectory[i][j].x - trajectory[i - 1][j].x) +
                        ((trajectory[i + 1][j].x - trajectory[i - 1][j].x) / 2.0f)) / 2.0f;

            float dy = ((trajectory[i][j].y - trajectory[i - 1][j].y) +
                        ((trajectory[i + 1][j].y - trajectory[i - 1][j].y) / 2.0f)) / 2.0f;

            float dz = ((trajectory[i][j].z - trajectory[i - 1][j].z) +
                        ((trajectory[i + 1][j].z - trajectory[i - 1][j].z) / 2.0f)) / 2.0f;

            trajectory[i][j].w = dw;
            trajectory[i][j].x = dx;
            trajectory[i][j].y = dy;
            trajectory[i][j].z = dz;
        }
    }
    // Copy first and last frames as is
    for (int i = 0; i < JOINT_COUNT; i++) {
        trajectory[0][i] = trajectory[1][i];
    }
    for (int i = 0; i < JOINT_COUNT; i++) {
        trajectory[trajectory.size() - 1][i] = trajectory[trajectory.size() - 2][i];
    }
}


float *Dtw::wddtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                  std::function<float(const Quaternion_ *, const Quaternion_ *,
                                      const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    std::vector<Quaternion_ *> inp_traj_copy = deep_copy(inp_traj);
    std::vector<Quaternion_ *> ref_traj_copy = deep_copy(ref_traj);

    derivative_transform(inp_traj_copy);
    derivative_transform(ref_traj_copy);

    const int n = inp_traj_copy.size();
    const int m = ref_traj_copy.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;

    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float weight = MLWF(i, j, g, w_max, m_c, ratio);
            float cost = weight *
                         func(inp_traj_copy[i - 1], ref_traj_copy[j - 1], AlgoSettings::getInstance().selected_joints);
            S[i * (m + 1) + j] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    for (const auto array: inp_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    for (const auto array: ref_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    return S;
}

float *Dtw::wddtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                  std::function<float(const Quaternion_ *, const Quaternion_ *,
                                      const std::array<float, JOINT_COUNT> &jWeights)> &func, float g, float w_max) {
    std::vector<Quaternion_ *> inp_traj_copy = deep_copy(inp_traj);
    std::vector<Quaternion_ *> ref_traj_copy = deep_copy(ref_traj);

    derivative_transform(inp_traj_copy);
    derivative_transform(ref_traj_copy);

    const int n = inp_traj_copy.size();
    const int m = ref_traj_copy.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;

    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float weight = MLWF(i, j, g, w_max, m_c, ratio);
            float cost = weight *
                         func(inp_traj_copy[i - 1], ref_traj_copy[j - 1], AlgoSettings::getInstance().joint_weights);
            S[i * (m + 1) + j] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    for (const auto array: inp_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    for (const auto array: ref_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    return S;
}

float *Dtw::wddtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                  std::function<float(const Vec3D *, const Vec3D *,
                                      const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g, float w_max) {
    std::vector<Vec3D *> inp_traj_copy = deep_copy(inp_traj);
    std::vector<Vec3D *> ref_traj_copy = deep_copy(ref_traj);

    derivative_transform(inp_traj_copy);
    derivative_transform(ref_traj_copy);

    const int n = inp_traj_copy.size();
    const int m = ref_traj_copy.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;

    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float weight = MLWF(i, j, g, w_max, m_c, ratio);
            float cost = weight *
                         func(inp_traj_copy[i - 1], ref_traj_copy[j - 1], AlgoSettings::getInstance().selected_joints);
            S[i * (m + 1) + j] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    for (const auto array: inp_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    for (const auto array: ref_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    return S;
}

float *Dtw::wddtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                  std::function<float(const Vec3D *, const Vec3D *,
                                      const std::array<float, JOINT_COUNT> &jWeights)> &func, float g, float w_max) {
    std::vector<Vec3D *> inp_traj_copy = deep_copy(inp_traj);
    std::vector<Vec3D *> ref_traj_copy = deep_copy(ref_traj);

    derivative_transform(inp_traj_copy);
    derivative_transform(ref_traj_copy);

    const int n = inp_traj_copy.size();
    const int m = ref_traj_copy.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;

    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float weight = MLWF(i, j, g, w_max, m_c, ratio);
            float cost = weight *
                         func(inp_traj_copy[i - 1], ref_traj_copy[j - 1], AlgoSettings::getInstance().joint_weights);
            S[i * (m + 1) + j] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    for (const auto array: inp_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    for (const auto array: ref_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    return S;
}

float *Dtw::wdtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj, bool weighted,
                 float g, float w_max) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;
    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float cost = MLWF(i, j, g, w_max, m_c, ratio) *
                         (weighted ? EULER_FUNC_W(i - 1, j - 1) : EULER_FUNC_S(i - 1, j - 1));
            S[CURRENT_INDEX] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }
    return S;
}


float *Dtw::wddtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj, bool weighted,
                  float g, float w_max) {
    std::vector<EulerAngles *> inp_traj_copy = deep_copy(inp_traj);
    std::vector<EulerAngles *> ref_traj_copy = deep_copy(ref_traj);

    derivative_transform(inp_traj_copy);
    derivative_transform(ref_traj_copy);

    const int n = inp_traj_copy.size();
    const int m = ref_traj_copy.size();
    const float ratio = n >= m
                            ? static_cast<float>(n) / static_cast<float>(m)
                            : static_cast<float>(m) / static_cast<float>(n);
    const int m_c = (n + m) / 2;

    auto *S = (float *) (malloc((n + 1) * (m + 1) * sizeof(float)));
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = std::numeric_limits<float>::infinity();
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = std::numeric_limits<float>::infinity();
    }

    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= m; ++j) {
            float weight = MLWF(i, j, g, w_max, m_c, ratio);
            float cost = weight *
                         (weighted
                              ? ea_phi_1(inp_traj_copy[i - 1], ref_traj_copy[j - 1],
                                         AlgoSettings::getInstance().selected_joints)
                              : ea_phi_1_w(inp_traj_copy[i - 1], ref_traj_copy[j - 1],
                                           AlgoSettings::getInstance().joint_weights));
            S[i * (m + 1) + j] = cost + std::min({S[ABOVE_INDEX], S[LEFT_INDEX], S[DIAG_LEFT_INDEX]});
        }
    }

    for (const auto array: inp_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    for (const auto array: ref_traj_copy) {
        free(array);
        inp_traj_copy.clear();
    }
    return S;
}
