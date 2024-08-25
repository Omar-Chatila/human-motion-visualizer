#include "edit_distance.h"

#define current i * (m + 1) + j
#define above ((i - 1) * (m + 1) + j)
#define left i * (m + 1) + (j - 1)
#define diag_left ((i - 1) * (m + 1) + (j-1))

bool
EditDistance::match(Vec3D *vec1, Vec3D *vec2, float epsilon, std::function<float(const Vec3D *, const Vec3D *,
                        const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    return func(vec1, vec2, JOINT_SELECTION) < epsilon;
}

bool
EditDistance::match(Vec3D *vec1, Vec3D *vec2, float epsilon, std::function<float(const Vec3D *, const Vec3D *,
                        const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    return func(vec1, vec2, JOINT_WEIGHTS) < epsilon;
}

bool EditDistance::match(Quaternion_ *vec1, Quaternion_ *vec2, float epsilon,
                         std::function<float(const Quaternion_ *, const Quaternion_ *,
                                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    return func(vec1, vec2, JOINT_SELECTION) < epsilon;
}

bool EditDistance::match(Quaternion_ *vec1, Quaternion_ *vec2, float epsilon,
                         std::function<float(const Quaternion_ *, const Quaternion_ *,
                                             const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    return func(vec1, vec2, JOINT_WEIGHTS) < epsilon;
}

bool EditDistance::match(EulerAngles *vec1, EulerAngles *vec2, float epsilon, bool weighted) {
    if (weighted)
        return ea_phi_1(vec1, vec2, AlgoSettings::getInstance().selected_joints) < epsilon;
    return ea_phi_1_w(vec1, vec2, AlgoSettings::getInstance().joint_weights) < epsilon;
}

int EditDistance::edr(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon,
                      std::function<float(const Vec3D *, const Vec3D *,
                                          const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    const size_t n = inpF.size();
    const size_t m = refF.size();
    auto *S = new int[(n + 1) * (m + 1)];
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = i;
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = j;
    }

    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            int subcost = 1;
            if (match(inpF[i - 1], refF[j - 1], epsilon, func)) {
                subcost = 0;
            }
            S[current] = subcost
                         + std::min({S[above], S[left], S[diag_left]});
        }
    }

    int result = S[(n + 1) * (m + 1) - 1];
    delete[] S;
    return result;
}

int EditDistance::edr(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon,
                      std::function<float(const Vec3D *, const Vec3D *,
                                          const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    const size_t n = inpF.size();
    const size_t m = refF.size();
    auto *S = new int[(n + 1) * (m + 1)];
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = i;
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = j;
    }

    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            int subcost = 1;
            if (match(inpF[i - 1], refF[j - 1], epsilon, func)) {
                subcost = 0;
            }
            S[current] = subcost
                         + std::min({S[above], S[left], S[diag_left]});
        }
    }

    int result = S[(n + 1) * (m + 1) - 1];
    delete[] S;
    return result;
}

int EditDistance::edr(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    const size_t n = inpF.size();
    const size_t m = refF.size();
    auto *S = new int[(n + 1) * (m + 1)];
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = i;
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = j;
    }

    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            int subcost = 1;
            if (match(inpF[i - 1], refF[j - 1], epsilon, func)) {
                subcost = 0;
            }
            S[current] = subcost
                         + std::min({S[above], S[left], S[diag_left]});
        }
    }

    int result = S[(n + 1) * (m + 1) - 1];
    delete[] S;
    return result;
}

int EditDistance::edr(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    const size_t n = inpF.size();
    const size_t m = refF.size();
    auto *S = new int[(n + 1) * (m + 1)];
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = i;
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = j;
    }

    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            int subcost = 1;
            if (match(inpF[i - 1], refF[j - 1], epsilon, func)) {
                subcost = 0;
            }
            S[current] = subcost
                         + std::min({S[above], S[left], S[diag_left]});
        }
    }

    int result = S[(n + 1) * (m + 1) - 1];
    delete[] S;
    return result;
}

int EditDistance::edr(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, float epsilon,
                      bool weighted) {
    const size_t n = inpF.size();
    const size_t m = refF.size();
    auto *S = new int[(n + 1) * (m + 1)];
    S[0] = 0;
    for (int i = 1; i <= n; ++i) {
        S[i * (m + 1)] = i;
    }
    for (int j = 1; j <= m; ++j) {
        S[j] = j;
    }

    for (int i = 1; i <= n; i++) {
        for (int j = 1; j <= m; j++) {
            int subcost = 1;
            if (match(inpF[i - 1], refF[j - 1], epsilon, weighted)) {
                subcost = 0;
            }
            S[current] = subcost
                         + std::min({S[above], S[left], S[diag_left]});
        }
    }

    int result = S[(n + 1) * (m + 1) - 1];
    delete[] S;
    return result;
}
