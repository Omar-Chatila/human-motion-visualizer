#include "lcss.h"
#include "algo_settings.h"
#include <cmath>

bool LCSS::match(const Vec3D &vec1, const Vec3D &vec2, const float epsilon,
                 const std::function<float(const Vec3D &, const Vec3D &)> &func) {
    return func(vec1, vec2) < epsilon;
}

bool LCSS::match(const Vec3D *vec1, const Vec3D *vec2, const float epsilon,
                 const std::function<float(const Vec3D *, const Vec3D *)> &func) {
    return func(vec1, vec2) < epsilon;
}

bool LCSS::match(const Quaternion_ *vec1, const Quaternion_ *vec2, const float epsilon,
                 const std::function<float(const Quaternion_ *, const Quaternion_ *,
                                           const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    return func(vec1, vec2, AlgoSettings::getInstance().selected_joints) < epsilon;
}

bool LCSS::match(const EulerAngles *vec1, const EulerAngles *vec2, const float epsilon, const bool weighted) {
    if (weighted)
        return ea_phi_1(vec1, vec2, AlgoSettings::getInstance().selected_joints) < epsilon;
    return ea_phi_1_w(vec1, vec2, AlgoSettings::getInstance().joint_weights) < epsilon;
}


#define INDEX(x, y) ((x)* (m + 1) + (y))

float
LCSS::lcss(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon, float delta,
           std::function<float(const Quaternion_ *, const Quaternion_ *,
                               const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *L = new float[(n + 1) * (m + 1)]();
    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            if (static_cast<float>(std::abs(i - j)) <= delta &&
                func(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().selected_joints) < epsilon) {
                L[INDEX(i, j)] = 1 + L[INDEX(i - 1, j - 1)];
            } else {
                L[INDEX(i, j)] = std::max(L[INDEX(i - 1, j)], L[INDEX(i, j - 1)]);
            }
        }
    }
    const float result = L[INDEX(n, m)];
    delete[] L;
    return 1 - result / static_cast<float>(std::min(n, m));
}

float
LCSS::lcss(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon, float delta,
           std::function<float(const Quaternion_ *, const Quaternion_ *,
                               const std::array<float, JOINT_COUNT> &jWeights)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *L = new float[(n + 1) * (m + 1)]();
    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            if (static_cast<float>(std::abs(i - j)) <= delta &&
                func(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().joint_weights) < epsilon) {
                L[INDEX(i, j)] = 1 + L[INDEX(i - 1, j - 1)];
            } else {
                L[INDEX(i, j)] = std::max(L[INDEX(i - 1, j)], L[INDEX(i, j - 1)]);
            }
        }
    }
    float result = L[INDEX(n, m)];
    delete[] L;
    return 1 - result / static_cast<float>(std::min(n, m));
}

float
LCSS::lcss(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon, float delta,
           std::function<float(const Vec3D *, const Vec3D *,
                               const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *L = new float[(n + 1) * (m + 1)]();
    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            if (static_cast<float>(std::abs(i - j)) <= delta &&
                func(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().selected_joints) < epsilon) {
                L[INDEX(i, j)] = 1 + L[INDEX(i - 1, j - 1)];
            } else {
                L[INDEX(i, j)] = std::max(L[INDEX(i - 1, j)], L[INDEX(i, j - 1)]);
            }
        }
    }
    const float result = L[INDEX(n, m)];
    delete[] L;
    return 1 - result / static_cast<float>(std::min(n, m));
}

float
LCSS::lcss(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon, float delta,
           std::function<float(const Vec3D *, const Vec3D *,
                               const std::array<float, JOINT_COUNT> &jWeights)> &func) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *L = new float[(n + 1) * (m + 1)]();
    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            if (static_cast<float>(std::abs(i - j)) <= delta &&
                func(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().joint_weights) < epsilon) {
                L[INDEX(i, j)] = 1 + L[INDEX(i - 1, j - 1)];
            } else {
                L[INDEX(i, j)] = std::max(L[INDEX(i - 1, j)], L[INDEX(i, j - 1)]);
            }
        }
    }
    float result = L[INDEX(n, m)];
    delete[] L;
    return 1 - result / static_cast<float>(std::min(n, m));
}

float LCSS::lcss(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, const float epsilon,
                 const float delta, const bool weighted) {
    size_t n = inpF.size();
    size_t m = refF.size();
    auto *L = new float[(n + 1) * (m + 1)]();
    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            if (static_cast<float>(std::abs(i - j)) <= delta &&
                (weighted
                     ? ea_phi_1_w(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().joint_weights) < epsilon
                     : ea_phi_1(inpF[i - 1], refF[j - 1], AlgoSettings::getInstance().selected_joints) < epsilon)) {
                L[INDEX(i, j)] = 1 + L[INDEX(i - 1, j - 1)];
            } else {
                L[INDEX(i, j)] = std::max(L[INDEX(i - 1, j)], L[INDEX(i, j - 1)]);
            }
        }
    }
    float result = L[INDEX(n, m)];
    delete[] L;
    return 1 - result / static_cast<float>(std::min(n, m));
}

