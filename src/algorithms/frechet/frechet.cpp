#include "frechet.h"
#include "algo_settings.h"
#include <cassert>
#include <fstream>

#include "LCDFM.h"

#define INDEX(x, y) ((x)* (m) + (y))

float Frechet::frechet(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                       std::function<float(const Quaternion_ *, const Quaternion_ *,
                                           const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *C = new float[n * m]();
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            float d = func(inpF[i], refF[j], AlgoSettings::getInstance().selected_joints);
            if (i > 0 && j > 0)
                C[INDEX(i, j)] = std::max(
                    std::min(C[INDEX(i - 1, j)], std::min(C[INDEX(i - 1, j - 1)], C[INDEX(i, j - 1)])), d);
            else if (i > 0 && j == 0)
                C[INDEX(i, j)] = std::max(C[INDEX(i - 1, 0)], d);
            else if (i == 0 && j > 0)
                C[INDEX(i, j)] = std::max(C[INDEX(0, j - 1)], d);
            else
                C[INDEX(i, j)] = d;
        }
    }
    float result = C[(n) * (m) - 1];
    delete[] C;
    return result;
}

float Frechet::frechet(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                       std::function<float(const Quaternion_ *, const Quaternion_ *,
                                           const std::array<float, JOINT_COUNT> &jWeights)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    float *C = new float[n * m]();
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            float d = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
            if (i > 0 && j > 0)
                C[INDEX(i, j)] = std::max(
                    std::min(C[INDEX(i - 1, j)], std::min(C[INDEX(i - 1, j - 1)], C[INDEX(i, j - 1)])), d);
            else if (i > 0 && j == 0)
                C[INDEX(i, j)] = std::max(C[INDEX(i - 1, 0)], d);
            else if (i == 0 && j > 0)
                C[INDEX(i, j)] = std::max(C[INDEX(0, j - 1)], d);
            else
                C[INDEX(i, j)] = d;
        }
    }
    float result = C[(n) * (m) - 1];
    delete[] C;
    return result;
}

float Frechet::frechet(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                       std::function<float(const Vec3D *, const Vec3D *,
                                           const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *C = new float[n * m]();
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            float d = func(inpF[i], refF[j], AlgoSettings::getInstance().selected_joints);
            if (i > 0 && j > 0)
                C[INDEX(i, j)] = std::max(
                    std::min(C[INDEX(i - 1, j)], std::min(C[INDEX(i - 1, j - 1)], C[INDEX(i, j - 1)])), d);
            else if (i > 0 && j == 0)
                C[INDEX(i, j)] = std::max(C[INDEX(i - 1, 0)], d);
            else if (i == 0 && j > 0)
                C[INDEX(i, j)] = std::max(C[INDEX(0, j - 1)], d);
            else
                C[INDEX(i, j)] = d;
        }
    }
    float result = C[(n) * (m) - 1];
    delete[] C;
    return result;
}

float Frechet::frechet(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                       std::function<float(const Vec3D *, const Vec3D *,
                                           const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    float *C = new float[n * m]();
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            float d = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
            if (i > 0 && j > 0)
                C[INDEX(i, j)] = std::max(
                    std::min(C[INDEX(i - 1, j)], std::min(C[INDEX(i - 1, j - 1)], C[INDEX(i, j - 1)])), d);
            else if (i > 0 && j == 0)
                C[INDEX(i, j)] = std::max(C[INDEX(i - 1, 0)], d);
            else if (i == 0 && j > 0)
                C[INDEX(i, j)] = std::max(C[INDEX(0, j - 1)], d);
            else
                C[INDEX(i, j)] = d;
        }
    }
    float result = C[(n) * (m) - 1];
    delete[] C;
    return result;
}

float Frechet::frechet(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, bool weighted) {
    size_t n = inpF.size();
    size_t m = refF.size();
    float *C = new float[n * m]();
    auto jointW = AlgoSettings::getInstance().joint_weights;
    auto jointS = AlgoSettings::getInstance().selected_joints;
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < m; j++) {
            float dist = weighted
                             ? ea_phi_1_w(inpF[i], refF[j], jointW)
                             : ea_phi_1(inpF[i], refF[j], jointS);
            if (i > 0 && j > 0)
                C[INDEX(i, j)] = std::max(
                    std::min(C[INDEX(i - 1, j)], std::min(C[INDEX(i - 1, j - 1)], C[INDEX(i, j - 1)])), dist);
            else if (i > 0 && j == 0)
                C[INDEX(i, j)] = std::max(C[INDEX(i - 1, 0)], dist);
            else if (i == 0 && j > 0)
                C[INDEX(i, j)] = std::max(C[INDEX(0, j - 1)], dist);
            else
                C[INDEX(i, j)] = dist;
        }
    }
    float result = C[(n) * (m) - 1];
    delete[] C;
    return result;
}

#define IDX(i, j) (i * m + j)

std::tuple<float, std::vector<int>, float *> Frechet::locally_correct_matching(const std::vector<Quaternion_ *> &inpF,
                                                                               const std::vector<Quaternion_ *> &refF,
                                                                               std::function<float(
                                                                                   const Quaternion_ *,
                                                                                   const Quaternion_ *,
                                                                                   const std::array<bool, JOINT_COUNT> &
                                                                                   selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = getCostMatrix(inpF, refF, func);

    LCDFM frechet_matching(G, n, m);
    auto [path, cost] = frechet_matching.ComputeDiscreteLCFM();
    std::tuple<float, std::vector<int>, float *> result = {cost, path, G};
    return result;
}

std::tuple<float, std::vector<int>, float *> Frechet::locally_correct_matching(const std::vector<Quaternion_ *> &inpF,
                                                                               const std::vector<Quaternion_ *> &refF,
                                                                               std::function<float(
                                                                                   const Quaternion_ *,
                                                                                   const Quaternion_ *,
                                                                                   const std::array<float, JOINT_COUNT>
                                                                                   &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
        }
    }

    LCDFM frechet_matching(G, n, m);
    auto [path, cost] = frechet_matching.ComputeDiscreteLCFM();
    std::tuple result = {cost, path, G};

    return result;
}

std::tuple<float, std::vector<int>, float *> Frechet::locally_correct_matching(const std::vector<Vec3D *> &inpF,
                                                                               const std::vector<Vec3D *> &refF,
                                                                               std::function<float(
                                                                                   const Vec3D *,
                                                                                   const Vec3D *,
                                                                                   const std::array<bool, JOINT_COUNT> &
                                                                                   selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = getCostMatrix(inpF, refF, func);

    LCDFM frechet_matching(G, n, m);
    auto [path, cost] = frechet_matching.ComputeDiscreteLCFM();
    std::tuple<float, std::vector<int>, float *> result = {cost, path, G};

    return result;
}

std::tuple<float, std::vector<int>, float *> Frechet::locally_correct_matching(const std::vector<Vec3D *> &inpF,
                                                                               const std::vector<Vec3D *> &refF,
                                                                               std::function<float(
                                                                                   const Vec3D *,
                                                                                   const Vec3D *,
                                                                                   const std::array<float, JOINT_COUNT>
                                                                                   &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
        }
    }

    LCDFM frechet_matching(G, n, m);
    auto [path, cost] = frechet_matching.ComputeDiscreteLCFM();
    std::tuple result = {cost, path, G};

    return result;
}

std::tuple<float, std::vector<int>, float *> Frechet::locally_correct_matching(
    const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF,
    bool weighted) {
    const int n = inpF.size();
    const int m = refF.size();
    auto jointW = AlgoSettings::getInstance().joint_weights;
    auto jointS = AlgoSettings::getInstance().selected_joints;
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            const float dist = weighted
                                   ? ea_phi_1_w(inpF[i], refF[j], jointW)
                                   : ea_phi_1(inpF[i], refF[j], jointS);
            G[IDX(i, j)] = dist;
        }
    }

    LCDFM frechet_matching(G, n, m);
    auto [path, cost] = frechet_matching.ComputeDiscreteLCFM();
    std::tuple<float, std::vector<int>, float *> result = {cost, path, G};

    return result;
}

float *Frechet::getCostMatrix(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                              std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().selected_joints);
        }
    }
    return G;
}

float *Frechet::getCostMatrix(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                              std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                  const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
        }
    }
    return G;
}

float *Frechet::getCostMatrix(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                              std::function<float(const Vec3D *, const Vec3D *,
                                                  const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().selected_joints);
        }
    }
    return G;
}

float *Frechet::getCostMatrix(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                              std::function<float(const Vec3D *, const Vec3D *,
                                                  const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
        }
    }
    return G;
}

float *Frechet::getCostMatrix(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF,
                              std::function<float(const EulerAngles *, const EulerAngles *,
                                                  const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().joint_weights);
        }
    }
    return G;
}

float *Frechet::getCostMatrix(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF,
                              std::function<float(const EulerAngles *, const EulerAngles *,
                                                  const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    const int n = inpF.size();
    const int m = refF.size();
    auto *G = static_cast<float *>(malloc(n * m * sizeof(float)));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            G[IDX(i, j)] = func(inpF[i], refF[j], AlgoSettings::getInstance().selected_joints);
        }
    }
    return G;
}
