#include "edit_distance.h"

#define INDEX(x, y) ((x)*arr2_lgt + (y))

/*
Please cite as:
@article{Marteau:2009:TWED,
author = {Marteau, Pierre-Francois},
        title = {Time Warp Edit Distance with Stiffness Adjustment for Time Series Matching},
        journal = {IEEE Trans. Pattern Anal. Mach. Intell.},
        issue_date = {February 2009},
        volume = {31},
        number = {2},
        month = feb,
        year = {2009},
        issn = {0162-8828},
        pages = {306--318},
        numpages = {13},
        url = {http://dx.doi.org/10.1109/TPAMI.2008.76},
doi = {10.1109/TPAMI.2008.76},
        acmid = {1496043},
        publisher = {IEEE Computer Society},
        address = {Washington, DC, USA},
keywords = {Dynamic programming, Pattern recognition, Pattern recognition, time series, algorithms, similarity measures., Similarity measures, algorithms, similarity measures., time series},
}
*/

float *EditDistance::twed(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float nu,
                          float lambda, std::function<float(const Vec3D *, const Vec3D *,
                                                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t arr1_lgt = inpF.size();
    size_t arr2_lgt = refF.size();
    auto *D = (float *) calloc(arr1_lgt * arr2_lgt, sizeof(float));
    for (unsigned int i = 1; i < arr1_lgt; i++) {
        D[INDEX(i, 0)] = std::numeric_limits<float>::infinity();
    }
    for (unsigned int i = 1; i < arr2_lgt; i++) {
        D[INDEX(0, i)] = std::numeric_limits<float>::infinity();
    }

    for (unsigned int i = 1; i < arr1_lgt; i++) {
        for (unsigned int j = 1; j < arr2_lgt; j++) {
            float del_a = D[INDEX(i - 1, j)]
                          + func(inpF[i - 1], inpF[i], JOINT_SELECTION)
                          + nu
                          + lambda;
            float del_b = D[INDEX(i, j - 1)]
                          + func(refF[j - 1], refF[j], JOINT_SELECTION)
                          + nu
                          + lambda;
            float match = D[INDEX(i - 1, j - 1)]
                          + func(inpF[i], refF[j], JOINT_SELECTION)
                          + func(inpF[i - 1], refF[j - 1], JOINT_SELECTION)
                          + 2 * nu * (std::fabs((float) i / (float) arr1_lgt - (float) j / (float) arr2_lgt));

            D[INDEX(i, j)] = std::min({match, del_a, del_b});
        }
    }
    return D;
}

float *EditDistance::twed(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float nu,
                          float lambda, std::function<float(const Vec3D *, const Vec3D *,
                                                            const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    size_t arr1_lgt = inpF.size();
    size_t arr2_lgt = refF.size();
    auto *D = (float *) calloc(arr1_lgt * arr2_lgt, sizeof(float));
    for (unsigned int i = 1; i < arr1_lgt; i++) {
        D[INDEX(i, 0)] = std::numeric_limits<float>::infinity();
    }
    for (unsigned int i = 1; i < arr2_lgt; i++) {
        D[INDEX(0, i)] = std::numeric_limits<float>::infinity();
    }

    for (unsigned int i = 1; i < arr1_lgt; i++) {
        for (unsigned int j = 1; j < arr2_lgt; j++) {
            float del_a = D[INDEX(i - 1, j)]
                          + func(inpF[i - 1], inpF[i], JOINT_WEIGHTS)
                          + nu
                          + lambda;
            float del_b = D[INDEX(i, j - 1)]
                          + func(refF[j - 1], refF[j], JOINT_WEIGHTS)
                          + nu
                          + lambda;
            float match = D[INDEX(i - 1, j - 1)]
                          + func(inpF[i], refF[j], JOINT_WEIGHTS)
                          + func(inpF[i - 1], refF[j - 1], JOINT_WEIGHTS)
                          + 2 * nu * (std::fabs((float) i / (float) arr1_lgt - (float) j / (float) arr2_lgt));

            D[INDEX(i, j)] = std::min({match, del_a, del_b});
        }
    }
    return D;
}

float *EditDistance::twed(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float nu,
                          float lambda, std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func) {
    size_t arr1_lgt = inpF.size();
    size_t arr2_lgt = refF.size();
    auto *D = (float *) calloc(arr1_lgt * arr2_lgt, sizeof(float));
    for (unsigned int i = 1; i < arr1_lgt; i++) {
        D[INDEX(i, 0)] = std::numeric_limits<float>::infinity();
    }
    for (unsigned int i = 1; i < arr2_lgt; i++) {
        D[INDEX(0, i)] = std::numeric_limits<float>::infinity();
    }

    for (unsigned int i = 1; i < arr1_lgt; i++) {
        for (unsigned int j = 1; j < arr2_lgt; j++) {
            float del_a = D[INDEX(i - 1, j)]
                          + func(inpF[i - 1], inpF[i], JOINT_SELECTION)
                          + nu
                          + lambda;
            float del_b = D[INDEX(i, j - 1)]
                          + func(refF[j - 1], refF[j], JOINT_SELECTION)
                          + nu
                          + lambda;
            float match = D[INDEX(i - 1, j - 1)]
                          + func(inpF[i], refF[j], JOINT_SELECTION)
                          + func(inpF[i - 1], refF[j - 1], JOINT_SELECTION)
                          + 2 * nu * (std::fabs((float) i / (float) arr1_lgt - (float) j / (float) arr2_lgt));

            D[INDEX(i, j)] = std::min({match, del_a, del_b});
        }
    }
    return D;
}

float *EditDistance::twed(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float nu,
                          float lambda, std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                            const std::array<float, JOINT_COUNT> &selectedJ)> &func) {
    size_t arr1_lgt = inpF.size();
    size_t arr2_lgt = refF.size();
    auto *D = (float *) calloc(arr1_lgt * arr2_lgt, sizeof(float));
    for (unsigned int i = 1; i < arr1_lgt; i++) {
        D[INDEX(i, 0)] = std::numeric_limits<float>::infinity();
    }
    for (unsigned int i = 1; i < arr2_lgt; i++) {
        D[INDEX(0, i)] = std::numeric_limits<float>::infinity();
    }

    for (unsigned int i = 1; i < arr1_lgt; i++) {
        for (unsigned int j = 1; j < arr2_lgt; j++) {
            float del_a = D[INDEX(i - 1, j)]
                          + func(inpF[i - 1], inpF[i], JOINT_WEIGHTS)
                          + nu
                          + lambda;
            float del_b = D[INDEX(i, j - 1)]
                          + func(refF[j - 1], refF[j], JOINT_WEIGHTS)
                          + nu
                          + lambda;
            float match = D[INDEX(i - 1, j - 1)]
                          + func(inpF[i], refF[j], JOINT_WEIGHTS)
                          + func(inpF[i - 1], refF[j - 1], JOINT_WEIGHTS)
                          + 2 * nu * (std::fabs((float) i / (float) arr1_lgt - (float) j / (float) arr2_lgt));

            D[INDEX(i, j)] = std::min({match, del_a, del_b});
        }
    }
    return D;
}

float *EditDistance::twed(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, float nu,
                          float lambda, bool weighted) {
    size_t arr1_lgt = inpF.size();
    size_t arr2_lgt = refF.size();
    auto *D = (float *) calloc(arr1_lgt * arr2_lgt, sizeof(float));
    for (unsigned int i = 1; i < arr1_lgt; i++) {
        D[INDEX(i, 0)] = std::numeric_limits<float>::infinity();
    }
    for (unsigned int i = 1; i < arr2_lgt; i++) {
        D[INDEX(0, i)] = std::numeric_limits<float>::infinity();
    }

    for (unsigned int i = 1; i < arr1_lgt; i++) {
        for (unsigned int j = 1; j < arr2_lgt; j++) {
            float del_a = D[INDEX(i - 1, j)]
                          + (weighted
                                 ? ea_phi_1_w(inpF[i - 1], inpF[i], JOINT_WEIGHTS)
                                 : ea_phi_1(inpF[i - 1], inpF[i], JOINT_SELECTION))
                          + nu
                          + lambda;
            float del_b = D[INDEX(i, j - 1)]
                          + (weighted
                                 ? ea_phi_1_w(refF[j - 1], refF[j], JOINT_WEIGHTS)
                                 : ea_phi_1(refF[j - 1], refF[j], JOINT_SELECTION))
                          + nu
                          + lambda;
            float match = D[INDEX(i - 1, j - 1)]
                          + (weighted
                                 ? ea_phi_1_w(inpF[i], refF[j], JOINT_WEIGHTS)
                                 : ea_phi_1(inpF[i], refF[j], JOINT_SELECTION))
                          + (weighted
                                 ? ea_phi_1_w(inpF[i - 1], refF[j - 1], JOINT_WEIGHTS)
                                 : ea_phi_1(inpF[i - 1], refF[j - 1], JOINT_SELECTION))
                          + 2 * nu * (std::fabs((float) i / (float) arr1_lgt - (float) j / (float) arr2_lgt));

            D[INDEX(i, j)] = std::min({match, del_a, del_b});
        }
    }
    return D;
}

std::pair<float, vector<int> > EditDistance::get_path_and_cost(float *D, const int arr1_lgt, const int arr2_lgt) {
    int i = arr1_lgt - 1;
    int j = arr2_lgt - 1;
    float cost = D[INDEX(i, j)];
    std::vector<int> path;
    while (i != 0 or j != 0) {
        path.push_back(INDEX(i - 1, j - 1));
        assert(path.back() >= 0);
        auto c1_ind = INDEX(i - 1, j - 1);
        auto c2_ind = INDEX(i - 1, j);
        auto c3_ind = INDEX(i, j - 1);

        auto c1 = D[c1_ind];
        auto c2 = D[c2_ind];
        auto c3 = D[c3_ind];

        if (c1 <= c2 && c1 <= c3) {
            // Keep data points in both time series
            i = i - 1;
            j = j - 1;
        } else if (c2 <= c3) {
            // Deletion in A
            i = i - 1;
        } else {
            // Deletion in B
            j = j - 1;
        }
    }
    path.push_back(INDEX(0, 0));
    assert(path.back() >= 0);
    std::ranges::reverse(path);
    free(D);
    return {cost, path};
}
