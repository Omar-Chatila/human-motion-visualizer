#ifndef DISTANCEMEASURES_HMT_FRECHET_H
#define DISTANCEMEASURES_HMT_FRECHET_H

#include <vector>
#include <functional>
#include "distance_measures.h"

// TODO: free cost arrays of LCDFM
class Frechet {
private:

public:
    static float
    frechet(Vec3D *v1, Vec3D *v2, int size_v1, int size_v2, std::function<float(const Vec3D &, const Vec3D &)> func);

    static float frechet(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                         std::function<float(const Vec3D *, const Vec3D *,
                                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float frechet(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF,
                         std::function<float(const Vec3D *, const Vec3D *,
                                             const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float frechet(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                         std::function<float(const Quaternion_ *, const Quaternion_ *,
                                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float frechet(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF,
                         std::function<float(const Quaternion_ *, const Quaternion_ *,
                                             const std::array<float, JOINT_COUNT> &jWeights)> &func);

    static float frechet(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, bool weighted);

    static std::tuple<float, std::vector<int>, float *> locally_correct_matching(const std::vector<Quaternion_ *> &inpF,
        const std::vector<Quaternion_ *> &refF,
        std::function<float(const Quaternion_ *, const Quaternion_ *,
                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static std::tuple<float, std::vector<int>, float *> locally_correct_matching(const std::vector<Quaternion_ *> &inpF,
        const std::vector<Quaternion_ *> &refF,
        std::function<float(const Quaternion_ *, const Quaternion_ *,
                            const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static std::tuple<float, std::vector<int>, float *> locally_correct_matching(const std::vector<Vec3D *> &inpF,
        const std::vector<Vec3D *> &refF,
        std::function<float(const Vec3D *, const Vec3D *,
                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static std::tuple<float, std::vector<int>, float *> locally_correct_matching(const std::vector<Vec3D *> &inpF,
        const std::vector<Vec3D *> &refF,
        std::function<float(const Vec3D *, const Vec3D *,
                            const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static std::tuple<float, std::vector<int>, float *> locally_correct_matching(const std::vector<EulerAngles *> &inpF,
        const std::vector<EulerAngles *> &refF, bool weighted);

    static float *getCostMatrix(const std::vector<Quaternion_ *> &inpF,
                                const std::vector<Quaternion_ *> &refF,
                                std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                    const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *getCostMatrix(const std::vector<Quaternion_ *> &inpF,
                                const std::vector<Quaternion_ *> &refF,
                                std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                    const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *getCostMatrix(const std::vector<Vec3D *> &inpF,
                                const std::vector<Vec3D *> &refF,
                                std::function<float(const Vec3D *, const Vec3D *,
                                                    const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *getCostMatrix(const std::vector<Vec3D *> &inpF,
                                const std::vector<Vec3D *> &refF,
                                std::function<float(const Vec3D *, const Vec3D *,
                                                    const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *getCostMatrix(const std::vector<EulerAngles *> &inpF,
                                const std::vector<EulerAngles *> &refF,
                                std::function<float(const EulerAngles *, const EulerAngles *,
                                                    const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *getCostMatrix(const std::vector<EulerAngles *> &inpF,
                                const std::vector<EulerAngles *> &refF,
                                std::function<float(const EulerAngles *, const EulerAngles *,
                                                    const std::array<bool, JOINT_COUNT> &selectedJ)> &func);
};


#endif //DISTANCEMEASURES_HMT_FRECHET_H
