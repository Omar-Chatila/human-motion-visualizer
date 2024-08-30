#include "msm.h"

#define EULER_FUNC_S(n, m) ea_phi_1(inpF[n], refF[m], AlgoSettings::getInstance().selected_joints)
#define EULER_FUNC_W(n, m) ea_phi_1_w(inpF[n], refF[m], AlgoSettings::getInstance().joint_weights)

std::pair<float, int *> MSM::MSM_Distance(const std::vector<Vec3D *> &inpF,
                                          const std::vector<Vec3D *> &refF,
                                          const std::function<float(
                                                  const Vec3D *, const Vec3D *,
                                                  const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float c) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *Cost = static_cast<float *>(malloc(n * m * sizeof(float)));
    auto *Traceback = new int[n * m]; // 0 for diagonal, 1 for up, 2 for left

    // Initialize
    Cost[0] = func(inpF[0], refF[0], JOINT_SELECTION);
    Traceback[0] = 0;
    for (int i = 1; i < n; i++) {
        Cost[i * m] = Cost[(i - 1) * m] + C(inpF[i], inpF[i - 1], refF[0], func, c);
        Traceback[i * m] = 1; // Up
    }
    for (int j = 1; j < m; j++) {
        Cost[j] = Cost[j - 1] + C(refF[j], inpF[0], refF[j - 1], func, c);
        Traceback[j] = 2; // Left
    }

    // Main Loop
    for (int i = 1; i < n; i++) {
        for (int j = 1; j < m; j++) {
            const float d1 = Cost[(i - 1) * m + (j - 1)] + func(inpF[i], refF[j], JOINT_SELECTION);
            const float d2 = Cost[(i - 1) * m + j] + C(inpF[i], inpF[i - 1], refF[j], func, c);
            const float d3 = Cost[i * m + (j - 1)] + C(refF[j], inpF[i], refF[j - 1], func, c);

            if (d1 <= d2 && d1 <= d3) {
                Cost[i * m + j] = d1;
                Traceback[i * m + j] = 0; // Diagonal
            } else if (d2 < d3) {
                Cost[i * m + j] = d2;
                Traceback[i * m + j] = 1; // Up
            } else {
                Cost[i * m + j] = d3;
                Traceback[i * m + j] = 2; // Left
            }
        }
    }
    float finalCost = Cost[m * n - 1];
    free(Cost);
    return std::make_pair(finalCost, Traceback);
}

std::pair<float, int *> MSM::MSM_Distance(const std::vector<Vec3D *> &inpF,
                                          const std::vector<Vec3D *> &refF,
                                          std::function<float(
                                                  const Vec3D *, const Vec3D *,
                                                  const std::array<float, JOINT_COUNT> &
                                                  selectedJ)> &func, float c) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *Cost = static_cast<float *>(malloc(n * m * sizeof(float)));
    auto *Traceback = new int[n * m]; // 0 for diagonal, 1 for up, 2 for left

    // Initialize
    Cost[0] = func(inpF[0], refF[0], JOINT_WEIGHTS);
    Traceback[0] = 0;
    for (int i = 1; i < n; i++) {
        Cost[i * m] = Cost[(i - 1) * m] + C(inpF[i], inpF[i - 1], refF[0], func, c);
        Traceback[i * m] = 1; // Up
    }
    for (int j = 1; j < m; j++) {
        Cost[j] = Cost[j - 1] + C(refF[j], inpF[0], refF[j - 1], func, c);
        Traceback[j] = 2; // Left
    }

    // Main Loop
    for (int i = 1; i < n; i++) {
        for (int j = 1; j < m; j++) {
            const float d1 = Cost[(i - 1) * m + (j - 1)] + func(inpF[i], refF[j], JOINT_WEIGHTS);
            const float d2 = Cost[(i - 1) * m + j] + C(inpF[i], inpF[i - 1], refF[j], func, c);
            const float d3 = Cost[i * m + (j - 1)] + C(refF[j], inpF[i], refF[j - 1], func, c);

            if (d1 <= d2 && d1 <= d3) {
                Cost[i * m + j] = d1;
                Traceback[i * m + j] = 0; // Diagonal
            } else if (d2 < d3) {
                Cost[i * m + j] = d2;
                Traceback[i * m + j] = 1; // Up
            } else {
                Cost[i * m + j] = d3;
                Traceback[i * m + j] = 2; // Left
            }
        }
    }
    float finalCost = Cost[m * n - 1];
    free(Cost);
    return std::make_pair(finalCost, Traceback);
}

std::pair<float, int *> MSM::MSM_Distance(const std::vector<Quaternion_ *> &inpF,
                                          const std::vector<Quaternion_ *> &refF,
                                          std::function<float(
                                                  const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<bool, JOINT_COUNT> &
                                                  selectedJ)> &func, float c) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *Cost = static_cast<float *>(malloc(n * m * sizeof(float)));
    auto *Traceback = new int[n * m]; // 0 for diagonal, 1 for up, 2 for left

    // Initialize
    Cost[0] = func(inpF[0], refF[0], JOINT_SELECTION);
    Traceback[0] = 0;
    for (int i = 1; i < n; i++) {
        Cost[i * m] = Cost[(i - 1) * m] + C(inpF[i], inpF[i - 1], refF[0], func, c);
        Traceback[i * m] = 1; // Up
    }
    for (int j = 1; j < m; j++) {
        Cost[j] = Cost[j - 1] + C(refF[j], inpF[0], refF[j - 1], func, c);
        Traceback[j] = 2; // Left
    }

    // Main Loop
    for (int i = 1; i < n; i++) {
        for (int j = 1; j < m; j++) {
            const float d1 = Cost[(i - 1) * m + (j - 1)] + func(inpF[i], refF[j], JOINT_SELECTION);
            const float d2 = Cost[(i - 1) * m + j] + C(inpF[i], inpF[i - 1], refF[j], func, c);
            const float d3 = Cost[i * m + (j - 1)] + C(refF[j], inpF[i], refF[j - 1], func, c);

            if (d1 <= d2 && d1 <= d3) {
                Cost[i * m + j] = d1;
                Traceback[i * m + j] = 0; // Diagonal
            } else if (d2 < d3) {
                Cost[i * m + j] = d2;
                Traceback[i * m + j] = 1; // Up
            } else {
                Cost[i * m + j] = d3;
                Traceback[i * m + j] = 2; // Left
            }
        }
    }
    float finalCost = Cost[m * n - 1];
    free(Cost);
    return std::make_pair(finalCost, Traceback);
}

std::pair<float, int *> MSM::MSM_Distance(const std::vector<Quaternion_ *> &inpF,
                                          const std::vector<Quaternion_ *> &refF,
                                          std::function<float(
                                                  const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<float, JOINT_COUNT> &
                                                  selectedJ)> &func, float c) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *Cost = static_cast<float *>(malloc(n * m * sizeof(float)));
    auto *Traceback = new int[n * m]; // 0 for diagonal, 1 for up, 2 for left

    // Initialize
    Cost[0] = func(inpF[0], refF[0], JOINT_WEIGHTS);
    Traceback[0] = 0;
    for (int i = 1; i < n; i++) {
        Cost[i * m] = Cost[(i - 1) * m] + C(inpF[i], inpF[i - 1], refF[0], func, c);
        Traceback[i * m] = 1; // Up
    }
    for (int j = 1; j < m; j++) {
        Cost[j] = Cost[j - 1] + C(refF[j], inpF[0], refF[j - 1], func, c);
        Traceback[j] = 2; // Left
    }

    // Main Loop
    for (int i = 1; i < n; i++) {
        for (int j = 1; j < m; j++) {
            const float d1 = Cost[(i - 1) * m + (j - 1)] + func(inpF[i], refF[j], JOINT_WEIGHTS);
            const float d2 = Cost[(i - 1) * m + j] + C(inpF[i], inpF[i - 1], refF[j], func, c);
            const float d3 = Cost[i * m + (j - 1)] + C(refF[j], inpF[i], refF[j - 1], func, c);

            if (d1 <= d2 && d1 <= d3) {
                Cost[i * m + j] = d1;
                Traceback[i * m + j] = 0; // Diagonal
            } else if (d2 < d3) {
                Cost[i * m + j] = d2;
                Traceback[i * m + j] = 1; // Up
            } else {
                Cost[i * m + j] = d3;
                Traceback[i * m + j] = 2; // Left
            }
        }
    }
    float finalCost = Cost[m * n - 1];
    free(Cost);
    return std::make_pair(finalCost, Traceback);
}


std::pair<float, int *> MSM::MSM_Distance(const std::vector<EulerAngles *> &inpF,
                                          const std::vector<EulerAngles *> &refF,
                                          bool weighted, float c) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *Cost = static_cast<float *>(malloc(n * m * sizeof(float)));
    auto *Traceback = new int[n * m]; // 0 for diagonal, 1 for up, 2 for left

    // Initialize
    Cost[0] = weighted ? EULER_FUNC_W(0, 0) : EULER_FUNC_S(0, 0);
    Traceback[0] = 0;
    for (int i = 1; i < n; i++) {
        Cost[i * m] = Cost[(i - 1) * m] + C(inpF[i], inpF[i - 1], refF[0], weighted, c);
        Traceback[i * m] = 1; // Up
    }
    for (int j = 1; j < m; j++) {
        Cost[j] = Cost[j - 1] + C(refF[j], inpF[0], refF[j - 1], weighted, c);
        Traceback[j] = 2; // Left
    }

    // Main Loop
    for (int i = 1; i < n; i++) {
        for (int j = 1; j < m; j++) {
            const float d1 = Cost[(i - 1) * m + (j - 1)] + (weighted ? EULER_FUNC_W(i, j) : EULER_FUNC_S(i, j));
            const float d2 = Cost[(i - 1) * m + j] + C(inpF[i], inpF[i - 1], refF[j], weighted, c);
            const float d3 = Cost[i * m + (j - 1)] + C(refF[j], inpF[i], refF[j - 1], weighted, c);

            if (d1 <= d2 && d1 <= d3) {
                Cost[i * m + j] = d1;
                Traceback[i * m + j] = 0; // Diagonal
            } else if (d2 < d3) {
                Cost[i * m + j] = d2;
                Traceback[i * m + j] = 1; // Up
            } else {
                Cost[i * m + j] = d3;
                Traceback[i * m + j] = 2; // Left
            }
        }
    }
    float finalCost = Cost[m * n - 1];
    free(Cost);
    return std::make_pair(finalCost, Traceback);
}

std::vector<int> MSM::getAlignment(const int n, const int m, const int Traceback[]) {
    std::vector<int> alignment;
    int i = n - 1;
    int j = m - 1;

    while (i > 0 || j > 0) {
        alignment.push_back(i * m + j);
        if (Traceback[i * m + j] == 0) {
            i--;
            j--;
        } else if (Traceback[i * m + j] == 1) {
            i--;
        } else {
            j--;
        }
    }

    alignment.push_back(0 * m + 0);
    std::ranges::reverse(alignment);
    delete[] Traceback;
    return alignment;
}




