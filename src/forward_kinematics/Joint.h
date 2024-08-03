//=============================================================================
//
//   Exercise code for the lecture
//   "Computer Animation"
//   by Prof. Dr. Mario Botsch, TU Dortmund
//
//   Copyright (C)  Computer Graphics Group, TU Dortmund.
//
//=============================================================================
#pragma once
//=============================================================================

#include <pmp/MatVec.h>
using namespace pmp;

#include <vector>

//== CLASS DEFINITION =========================================================

/** Class for representing joints in a skeleton hierarchy.
    The Joint stores a set of local and global matrices that define
    the posture of the skeleton. These matrices are stored in initial state
    and in the current animated state. It also stores the transformation
    from initial to animated global coordiantes, which are used for skinning.
    For inverse kinematics computations, each joint stores whether it is an
    effector and what its target position is.
 */

class Joint_ {
public:
    /// constructor
    Joint_(const char *name, const mat4 &local);

    /// recursively initialize global matrices from local matrices
    void initialize_kinematics();

    /// recursively update global matrices through forward kinematics
    void forward_kinematics();

    /// return current global translation of this joint
    /// (i.e., the origin of the joint's coordinate system)
    const vec3 get_global_translation() const;

    /// rotate the joint with index joint_idx around axis and angle
    void rotate_joint(vec3 axis, float angle);

    /// is root joint (parent==NULL)?
    bool is_root() const { return parent_ == NULL; }

public:
    /// name of this joint
    std::string name_;

    /// parent of this joint (NULL, if root)
    Joint_ *parent_;

    /// the children of this joint
    std::vector<Joint_ *> children_;

    /// the local transformation matrix in initial pose.
    /// is loaded from file, never changed, and hence constant
    const mat4 local_initial_;

    /// the global transformation matrix in initial pose.
    /// is computed through the init() method.
    mat4 global_initial_;

    /// the current local transformation matrix.
    /// maps from parents coordinate system to this coordinate system.
    /// is set by user or through playing an animation.
    mat4 local_;

    /// the current global transformation matrix.
    /// maps from the root coordinate system to this coordinate system.
    /// is computed form current local transformation through forward_kinematics()
    mat4 global_;

    /// the transformation mapping the initial global coordinate system to the
    /// current global coordinate system (global_ * inverse(global_initial)).
    /// this matrix is the given to the skinning method.
    mat4 transformation_;

    /// is joint an effector for inverse kinematics?
    bool is_effector_;

    /// target position for inverse kinematics
    vec3 target_;
};

//============================================================================
