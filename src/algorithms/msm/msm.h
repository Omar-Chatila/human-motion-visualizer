#ifndef MSM_H
#define MSM_H

#include <vector>
#include <fstream>
#include <functional>
#include "algo_settings.h"

#define JOINT_WEIGHTS AlgoSettings::getInstance().joint_weights
#define JOINT_SELECTION AlgoSettings::getInstance().selected_joints

class MSM {
private:
    static float C(const Vec3D *new_point, const Vec3D *x, const Vec3D *y, const std::function<float(
                       const Vec3D *, const Vec3D *,
                       const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float c = 0.5) {
        const float dist_new_x = func(new_point, x, JOINT_SELECTION);
        const float dist_new_y = func(new_point, y, JOINT_SELECTION);
        return c + std::min(dist_new_x, dist_new_y);
    }

    static float C(const Vec3D *new_point, const Vec3D *x, const Vec3D *y, const std::function<float(
                       const Vec3D *, const Vec3D *,
                       const std::array<float, JOINT_COUNT> &selectedJ)> &func, float c = 0.5) {
        const float dist_new_x = func(new_point, x, JOINT_WEIGHTS);
        const float dist_new_y = func(new_point, y, JOINT_WEIGHTS);
        return c + std::min(dist_new_x, dist_new_y);
    }

    static float C(const Quaternion_ *new_point, const Quaternion_ *x, const Quaternion_ *y, const std::function<float(
                       const Quaternion_ *, const Quaternion_ *,
                       const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float c = 0.5) {
        const float dist_new_x = func(new_point, x, JOINT_SELECTION);
        const float dist_new_y = func(new_point, y, JOINT_SELECTION);
        return c + std::min(dist_new_x, dist_new_y);
    }

    static float C(const Quaternion_ *new_point, const Quaternion_ *x, const Quaternion_ *y, const std::function<float(
                       const Quaternion_ *, const Quaternion_ *,
                       const std::array<float, JOINT_COUNT> &selectedJ)> &func, float c = 0.5) {
        const float dist_new_x = func(new_point, x, JOINT_WEIGHTS);
        const float dist_new_y = func(new_point, y, JOINT_WEIGHTS);
        return c + std::min(dist_new_x, dist_new_y);
    }

    static float C(const EulerAngles *new_point, const EulerAngles *x, const EulerAngles *y, bool weighted,
                   float c = 0.5) {
        const float dist_new_x = weighted
                                     ? ea_phi_1_w(new_point, x, JOINT_WEIGHTS)
                                     : ea_phi_1(new_point, x, JOINT_SELECTION);
        const float dist_new_y = weighted
                                     ? ea_phi_1_w(new_point, y, JOINT_WEIGHTS)
                                     : ea_phi_1(new_point, y, JOINT_SELECTION);
        return c + std::min(dist_new_x, dist_new_y);
    }

public:
    static std::pair<float, int *> MSM_Distance(const std::vector<Vec3D *> &inpF,
                                                const std::vector<Vec3D *> &refF,
                                                const std::function<float(const Vec3D *, const Vec3D *,
                                                                          const std::array<bool, JOINT_COUNT> &
                                                                          selectedJ)> &func, float c);

    static std::pair<float, int *> MSM_Distance(const std::vector<Vec3D *> &inpF,
                                                const std::vector<Vec3D *> &refF,
                                                std::function<float(const Vec3D *, const Vec3D *,
                                                                    const std::array<float, JOINT_COUNT> &
                                                                    selectedJ)> &func, float c);

    static std::pair<float, int *> MSM_Distance(const std::vector<Quaternion_ *> &inpF,
                                                const std::vector<Quaternion_ *> &refF,
                                                std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                                    const std::array<bool, JOINT_COUNT> &
                                                                    selectedJ)> &func, float c);

    static std::pair<float, int *> MSM_Distance(const std::vector<Quaternion_ *> &inpF,
                                                const std::vector<Quaternion_ *> &refF,
                                                std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                                    const std::array<float, JOINT_COUNT> &
                                                                    selectedJ)> &func, float c);

    static std::pair<float, int *> MSM_Distance(const std::vector<EulerAngles *> &inpF,
                                                const std::vector<EulerAngles *> &refF, bool weighted, float c);

    static std::vector<int> getAlignment(int n, int m, const int Traceback[]);
};
#endif
