#include "dtw.h"

float *Dtw::local_weights_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                              std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<float, JOINT_COUNT> &)> &func,
                              const Vec3D &w) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();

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
            float cost = func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().joint_weights);
            S[CURRENT_INDEX] = std::min(
                {S[ABOVE_INDEX] + w.z * cost, S[LEFT_INDEX] + w.y * cost, S[DIAG_LEFT_INDEX] + w.x * cost});
        }
    }
    //write_matrix_to_file(S, n + 1, m + 1, "dtw_matrix.txt");
    return S;
}

float *Dtw::local_weights_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                              std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<bool, JOINT_COUNT> &)> &func, const Vec3D &w) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();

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
            float cost = func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().selected_joints);
            S[CURRENT_INDEX] = std::min(
                {S[ABOVE_INDEX] + w.z * cost, S[LEFT_INDEX] + w.y * cost, S[DIAG_LEFT_INDEX] + w.x * cost});
        }
    }
    //write_matrix_to_file(S, n + 1, m + 1, "dtw_matrix.txt");
    return S;
}

float *Dtw::local_weights_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                              std::function<float(const Vec3D *, const Vec3D *,
                                                  const std::array<float, JOINT_COUNT> &)> &func,
                              const Vec3D &w) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();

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
            float cost = func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().joint_weights);
            S[CURRENT_INDEX] = std::min(
                {S[ABOVE_INDEX] + w.z * cost, S[LEFT_INDEX] + w.y * cost, S[DIAG_LEFT_INDEX] + w.x * cost});
        }
    }
    //write_matrix_to_file(S, n + 1, m + 1, "dtw_matrix.txt");
    return S;
}

float *Dtw::local_weights_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                              std::function<float(const Vec3D *, const Vec3D *,
                                                  const std::array<bool, JOINT_COUNT> &)> &func, const Vec3D &w) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();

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
            float cost = func(inp_traj[i - 1], ref_traj[j - 1], AlgoSettings::getInstance().selected_joints);
            S[CURRENT_INDEX] = std::min(
                {S[ABOVE_INDEX] + w.z * cost, S[LEFT_INDEX] + w.y * cost, S[DIAG_LEFT_INDEX] + w.x * cost});
        }
    }
    //write_matrix_to_file(S, n + 1, m + 1, "dtw_matrix.txt");
    return S;
}

float *Dtw::local_weights_dtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                              bool weighted, const Vec3D &weights) {
    const int n = inp_traj.size();
    const int m = ref_traj.size();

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
            float cost = (weighted ? EULER_FUNC_W(i - 1, j - 1) : EULER_FUNC_S(i - 1, j - 1));
            S[CURRENT_INDEX] = std::min(
                {
                    S[ABOVE_INDEX] + weights.z * cost, S[LEFT_INDEX] + weights.y * cost,
                    S[DIAG_LEFT_INDEX] + weights.x * cost
                });
        }
    }
    //write_matrix_to_file(S, n + 1, m + 1, "dtw_matrix.txt");
    return S;
}
