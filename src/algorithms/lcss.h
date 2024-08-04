#ifndef DISTANCEMEASURES_HMT_LCSS_H
#define DISTANCEMEASURES_HMT_LCSS_H

#include <vector>
#include <fstream>
#include <sstream>
#include <functional>
#include "distance_measures.h"


class LCSS {
private:
    static bool match(const Vec3D &vec1, const Vec3D &vec2, float epsilon,
                      const std::function<float(const Vec3D &, const Vec3D &)> &func);

    static bool match(const Vec3D *vec1, const Vec3D *vec2, float epsilon, const
                      std::function<float(const Vec3D *, const Vec3D *)> &func);

    static bool
    match(const Quaternion_ *vec1, const Quaternion_ *vec2, float epsilon, const std::function<float(
              const Quaternion_ *, const Quaternion_ *,
              const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static bool match(const EulerAngles *vec1, const EulerAngles *vec2, float epsilon, bool weighted);

public:
    static float const lcss(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon,
                            std::function<float(const Vec3D *, const Vec3D *)> &func);

    static float
    lcss(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon, float delta,
         std::function<float(const Quaternion_ *, const Quaternion_ *,
                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float
    lcss(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon, float delta,
         std::function<float(const Quaternion_ *, const Quaternion_ *,
                             const std::array<float, JOINT_COUNT> &jWeights)> &func);

    static float
    lcss(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon, float delta,
         std::function<float(const Vec3D *, const Vec3D *,
                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float
    lcss(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon, float delta,
         std::function<float(const Vec3D *, const Vec3D *,
                             const std::array<float, JOINT_COUNT> &jWeights)> &func);

    static float
    lcss(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, float epsilon, float delta,
         bool weighted);
};


#endif //DISTANCEMEASURES_HMT_LCSS_H
