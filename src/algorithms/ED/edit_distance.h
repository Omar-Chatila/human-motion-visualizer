#ifndef DISTANCEMEASURES_HMT_EDIT_DISTANCE_H
#define DISTANCEMEASURES_HMT_EDIT_DISTANCE_H

#include <vector>
#include <fstream>
#include <sstream>
#include <functional>
#include "algo_settings.h"

#define JOINT_WEIGHTS AlgoSettings::getInstance().joint_weights
#define JOINT_SELECTION AlgoSettings::getInstance().selected_joints

using std::pair, std::vector;

class EditDistance {
private:
    static bool
    match(Vec3D *vec1, Vec3D *vec2, float epsilon, std::function<float(const Vec3D *, const Vec3D *,
                                                                       const std::array<bool, JOINT_COUNT> &selectedJ)>
          &func);

    static bool
    match(Vec3D *vec1, Vec3D *vec2, float epsilon, std::function<float(const Vec3D *, const Vec3D *,
                                                                       const std::array<float, JOINT_COUNT> &selectedJ)>
          &func);

    static bool
    match(Quaternion_ *vec1, Quaternion_ *vec2, float epsilon, std::function<float(
              const Quaternion_ *, const Quaternion_ *,
              const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static bool
    match(Quaternion_ *vec1, Quaternion_ *vec2, float epsilon, std::function<float(
              const Quaternion_ *, const Quaternion_ *,
              const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static bool match(EulerAngles *vec1, EulerAngles *vec2, float epsilon, bool weighted);

public:
    static int edr(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon,
                   std::function<float(const Vec3D *, const Vec3D *,
                                       const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static int edr(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float epsilon,
                   std::function<float(const Vec3D *, const Vec3D *,
                                       const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static int edr(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon,
                   std::function<float(const Quaternion_ *, const Quaternion_ *,
                                       const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static int edr(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, float epsilon,
                   bool weighted);

    static int edr(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float epsilon,
                   std::function<float(const Quaternion_ *, const Quaternion_ *,
                                       const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    // lambda := Penalty for deletion operation
    // nu     := Elasticity parameter - nu >=0 needed for distance measure
    static float
    *twed(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float nu, float lambda,
          std::function<float(const Vec3D *, const Vec3D *,
                              const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *twed(const std::vector<Vec3D *> &inpF, const std::vector<Vec3D *> &refF, float nu, float lambda,
                       std::function<float(const Vec3D *, const Vec3D *,
                                           const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *
    twed(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float nu, float lambda,
         std::function<float(const Quaternion_ *, const Quaternion_ *,
                             const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *
    twed(const std::vector<Quaternion_ *> &inpF, const std::vector<Quaternion_ *> &refF, float nu, float lambda,
         std::function<float(const Quaternion_ *, const Quaternion_ *,
                             const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *
    twed(const std::vector<EulerAngles *> &inpF, const std::vector<EulerAngles *> &refF, float nu, float lambda,
         bool weighted);

    static std::pair<float, std::vector<int> > get_path_and_cost(const float *D, int n, int m);
};

#endif
