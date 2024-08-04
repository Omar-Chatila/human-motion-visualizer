#ifndef DISTANCEMEASURES_HMT_DTW_H
#define DISTANCEMEASURES_HMT_DTW_H

#include <vector>
#include <fstream>
#include <sstream>
#include <functional>
#include <armadillo>
#include "distance_measures.h"
#include "algo_settings.h"

#define INDEX(x, y) ((x)* (m + 1) + (y))
#define INDEX2(x, y, M) ((x) * (M + 3) + (y))
#define WEIGHT_F(n, m) func(inp_traj[n], ref_traj[m], AlgoSettings::getInstance().joint_weights)
#define SELECT_F(n, m) func(inp_traj[n], ref_traj[m], AlgoSettings::getInstance().selected_joints)
#define EULER_FUNC_S(n, m) ea_phi_1(inp_traj[n], ref_traj[m], AlgoSettings::getInstance().selected_joints)
#define EULER_FUNC_W(n, m) ea_phi_1_w(inp_traj[n], ref_traj[m], AlgoSettings::getInstance().joint_weights)

#define CURRENT_INDEX i * (m + 1) + j
#define ABOVE_INDEX ((i - 1) * (m + 1) + j)
#define LEFT_INDEX i * (m + 1) + (j - 1)
#define DIAG_LEFT_INDEX ((i - 1) * (m + 1) + (j-1))

/**
 * @class Dtw
 * @brief A class providing various Dynamic Time Warping (DTW) algorithms for trajectory analysis.
 */
class Dtw {
public:
    /**
     * @brief Creates a deep copy of a vector of Quaternion pointers.
     * @param original The original vector to copy.
     * @return A new vector that is a deep copy of the original.
     */
    static std::vector<Quaternion_ *> deep_copy(const std::vector<Quaternion_ *> &original);

    /**
     * @brief Creates a deep copy of a vector of Vec3D pointers.
     * @param original The original vector to copy.
     * @return A new vector that is a deep copy of the original.
     */
    static std::vector<Vec3D *> deep_copy(const std::vector<Vec3D *> &original);

    /**
     * @brief Creates a deep copy of a vector of Euler Angles pointers.
     * @param original The original vector to copy.
     * @return A new vector that is a deep copy of the original.
     */
    static std::vector<EulerAngles *> deep_copy(const std::vector<EulerAngles *> &original);

    /**
     * @brief Computes the DTW distance between two trajectories of Vec3D.
    * @param inp_traj input trajectory.
    * @param ref_traj reference trajectory.
    * @param func Weighted Distance function to use.
     * @param func Selective Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                      std::function<float(const Vec3D *, const Vec3D *,
                                          const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
    * @brief Computes the DTW distance between two trajectories of Vec3D.
    * @param inp_traj First vector.
    * @param ref_traj Second vector.
    * @param func Weighted Distance function to use.
    * @return A pointer to the cost matrix.
    */
    static float *dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                      std::function<float(const Vec3D *, const Vec3D *,
                                          const std::array<float, JOINT_COUNT> &jointWeights)> &func);

    /**
     * @brief Computes the DTW distance between two trajectories of Quaternion pointers using a joint selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the DTW distance between two trajectories of Quaternion pointers using a weighting function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<float, JOINT_COUNT> &jWeights)> &func);

    /**
     * @brief Step size function that can omit frames but has lower vertical/horizontal alignment occurrences.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *ss1_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                          std::function<float(const Quaternion_ *, const Quaternion_ *,
                                              const std::array<float, JOINT_COUNT> &jWeights)> &func);

    /**
     * @brief Variant with step size function that can omit frames but has lower vertical/horizontal alignment occurrences.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *ss1_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                          std::function<float(const Quaternion_ *, const Quaternion_ *,
                                              const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Step size function that cannot omit frames but has lower vertical/horizontal alignment occurrences.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *ssc2_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                           std::function<float(const Quaternion_ *, const Quaternion_ *,
                                               const std::array<float, JOINT_COUNT> &jWeights)> &func);

    /**
     * @brief Step size function that cannot omit frames but has lower vertical/horizontal alignment occurrences.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *ssc2_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                           std::function<float(const Quaternion_ *, const Quaternion_ *,
                                               const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the weighted DTW distance between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param g Weight parameter.
     * @param w_max Maximum weight.
     * @return A pointer to the cost matrix.
     */
    static float *wdtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                       std::function<float(const Quaternion_ *, const Quaternion_ *,
                                           const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g,
                       float w_max);

    /**
     * @brief Computes the weighted DTW distance between two trajectories of Quaternion pointers using a weighting function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param g Weight parameter.
     * @param w_max Maximum weight.
     * @return A pointer to the cost matrix.
     */
    static float *wdtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                       std::function<float(const Quaternion_ *, const Quaternion_ *,
                                           const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g,
                       float w_max);

    /**
     * @brief Computes the weighted derivative DTW distance between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param g Weight parameter.
     * @param w_max Maximum weight.
     * @return A pointer to the cost matrix.
     */
    static float *wddtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                        std::function<float(const Quaternion_ *, const Quaternion_ *,
                                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g,
                        float w_max);

    /**
     * @brief Computes the weighted derivative DTW distance between two trajectories of Quaternion pointers using a weighting function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param g Weight parameter.
     * @param w_max Maximum weight.
     * @return A pointer to the cost matrix.
     */
    static float *wddtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                        std::function<float(const Quaternion_ *, const Quaternion_ *,
                                            const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g,
                        float w_max);

    /**
     * @brief Computes the weighted DTW distance between two trajectories of Vec3D pointers.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param g Weight parameter.
     * @param w_max Maximum weight.
     * @return A pointer to the cost matrix.
     */
    static float *wdtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                       std::function<float(const Vec3D *, const Vec3D *)> &func, float g, float w_max);


    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *get_cost_matrix(const std::vector<Quaternion_ *> &inp_traj,
                                  const std::vector<Quaternion_ *> &ref_traj,
                                  std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                      const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *get_cost_matrix(const std::vector<Quaternion_ *> &inp_traj,
                                  const std::vector<Quaternion_ *> &ref_traj,
                                  std::function<float(const Quaternion_ *, const Quaternion_ *,
                                                      const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *get_cost_matrix(const std::vector<Vec3D *> &inp_traj,
                                  const std::vector<Vec3D *> &ref_traj,
                                  std::function<float(const Vec3D *, const Vec3D *,
                                                      const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function.
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @return A pointer to the cost matrix.
     */
    static float *get_cost_matrix(const std::vector<Vec3D *> &inp_traj,
                                  const std::vector<Vec3D *> &ref_traj,
                                  std::function<float(const Vec3D *, const Vec3D *,
                                                      const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function with step-size condition 2
     * @param cost_matrix DTW matrix
     * @param n size of input trajectory
     * @param m size of reference trajectory
     * @return a pair, containing the cost of alignment and a vector storing the alignment path
     */
    static std::pair<float, std::vector<int> > get_cost_and_alignment_ss2(float *cost_matrix, int n, int m);

    /**
     * @brief Computes the cost matrix for DTW between two trajectories of Quaternion pointers using a selection function with step-size condition 2
     * @param cost_matrix DTW matrix
     * @param n size of input trajectory
     * @param m size of reference trajectory
     * @return a pair, containing the cost of alignment and a vector storing the alignment path
     */
    static std::pair<float, std::vector<int> > get_cost_and_alignment_ss1(float *cost_matrix, int n, int m);

    /**
     * @brief Retrieves the cost and alignment from the cost matrix.
     * @param cost_matrix The cost matrix.
     * @param n Number of rows.
     * @param m Number of columns.
     * @return A pair containing the final cost and the alignment path.
     */
    static std::pair<float, std::vector<int> > get_cost_and_alignment(float *cost_matrix, int n, int m);

    /**
     * @brief Computes the DTW distance between two trajectories of Quaternion pointers using a joint weighing function while applying 3 local weight parameters w_d, w_h, w_v to the respective indices
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param weights Vector containing the local weights in order of diagonal, horizontal and vertical
     * @return A pointer to the cost matrix.
     */
    static float *
    local_weights_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<float, JOINT_COUNT> &jWeights)> &func, const Vec3D &weights);

    /**
     * @brief Computes the DTW distance between two trajectories of Quaternion pointers using a joint selection function while applying 3 local weight parameters w_d, w_h, w_v to the respective indices
     * @param inp_traj Input trajectory.
     * @param ref_traj Reference trajectory.
     * @param func Distance function to use.
     * @param weights Vector containing the local weights in order of diagonal, horizontal and vertical
     * @return A pointer to the cost matrix.
     */
    static float *
    local_weights_dtw(const std::vector<Quaternion_ *> &inp_traj, const std::vector<Quaternion_ *> &ref_traj,
                      std::function<float(const Quaternion_ *, const Quaternion_ *,
                                          const std::array<bool, JOINT_COUNT> &selectedJ)> &func, const Vec3D &weights);


    static float *dtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                      bool weighted);

    static float *ss1_dtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                          bool weighted);

    static float *ssc2_dtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                           bool weighted);

    static float *wdtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                       bool weighted, float g, float w_max);

    static float *wddtw(const std::vector<EulerAngles *> &inp_traj, const std::vector<EulerAngles *> &ref_traj,
                        bool weighted, float g, float w_max);

    static float *local_weights_dtw(const std::vector<EulerAngles *> &inp_traj,
                                    const std::vector<EulerAngles *> &ref_traj,
                                    bool weighted, const Vec3D &weights);

    static float *ss1_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                          std::function<float(const Vec3D *, const Vec3D *,
                                              const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *ssc2_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                           std::function<float(const Vec3D *, const Vec3D *,
                                               const std::array<bool, JOINT_COUNT> &selectedJ)> &func);

    static float *wdtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                       std::function<float(const Vec3D *, const Vec3D *,
                                           const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g,
                       float w_max);

    static float *wddtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                        std::function<float(const Vec3D *, const Vec3D *,
                                            const std::array<bool, JOINT_COUNT> &selectedJ)> &func, float g,
                        float w_max);

    static float *local_weights_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                                    std::function<float(const Vec3D *, const Vec3D *,
                                                        const std::array<bool, JOINT_COUNT> &selectedJ)> &func,
                                    const Vec3D &weights);

    static float *ss1_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                          std::function<float(const Vec3D *, const Vec3D *,
                                              const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *ssc2_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                           std::function<float(const Vec3D *, const Vec3D *,
                                               const std::array<float, JOINT_COUNT> &selectedJ)> &func);

    static float *wdtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                       std::function<float(const Vec3D *, const Vec3D *,
                                           const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g,
                       float w_max);

    static float *wddtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                        std::function<float(const Vec3D *, const Vec3D *,
                                            const std::array<float, JOINT_COUNT> &selectedJ)> &func, float g,
                        float w_max);

    static float *local_weights_dtw(const std::vector<Vec3D *> &inp_traj, const std::vector<Vec3D *> &ref_traj,
                                    std::function<float(const Vec3D *, const Vec3D *,
                                                        const std::array<float, JOINT_COUNT> &selectedJ)> &func,
                                    const Vec3D &weights);

    /**
     * @brief Writes a matrix to a file.
     * @param S The matrix to write.
     * @param rows Number of rows in the matrix.
     * @param cols Number of columns in the matrix.
     * @param filename The name of the file.
     */
    static void write_matrix_to_file(float *S, int rows, int cols, const std::string &filename);
};

#endif
