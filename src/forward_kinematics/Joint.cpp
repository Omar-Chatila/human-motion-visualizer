//=============================================================================
//
//   Exercise code for the lecture
//   "Computer Animation"
//   by Prof. Dr. Mario Botsch, TU Dortmund
//
//   Copyright (C)  Computer Graphics Group, TU Dortmund.
//
//=============================================================================

//== INCLUDES =================================================================

#include "Joint.h"

//== IMPLEMENTATION ===========================================================

Joint_::Joint_(const char *name, const mat4 &local)
    : name_(name),
      parent_(NULL),
      local_initial_(local),
      local_(local),
      global_initial_(mat4::identity()),
      global_(mat4::identity()),
      transformation_(mat4::identity()),
      is_effector_(false) {
}

//-----------------------------------------------------------------------------

void Joint_::initialize_kinematics() {
    /**
   *
   *
   * - The initial local transformations are given (loaded from file)
   * - Calculate the initial global transformation matrix for this joint:
   *      `G[me] = G[parent] * L[me]`
   *   and store it in `global_` and `global_initial_`.
   *   This is the matrix that transforms this joint
   *   from the origin to its global position.
   *
   * Hints:
   * - The root joint does not have a parent, hence G[me] = L[me].
   *
   */

#ifndef STRIP_CODE

    // from local to global
    if (parent_) {
        global_ = parent_->global_ * local_;
    } else {
        global_ = local_;
    }

    // store initial global matrix
    global_initial_ = global_;

#endif // STRIP_CODE

    for (auto joint: children_) {
        joint->initialize_kinematics();
    }
}

//-----------------------------------------------------------------------------

void Joint_::forward_kinematics() {
    /**
   *
   *
   * - Calculate the current global transformation matrix for this joint:
   *      `G[me] = G[parent] * L[me]`
   *   and store it in the variable global_.
   * - Compute the final skinning transformation matrix
   *      `T[me] = `G[me] * G_initial[me]^-1`
   *   and store it in `transformation_`.
   *
   * Hints:
   * - The root joint does not have a parent, hence `G[me] = L[me]`
   * - The code is very similar to the initialization of the forward kinematic
   *   in the `initialize_kinematics()` method
   * - the `inverse(...)` function computes the inverse of a matrix
   */

#ifndef STRIP_CODE

    if (parent_) {
        global_ = parent_->global_ * local_;
    } else {
        global_ = local_;
    }

    transformation_ = global_ * inverse(global_initial_);

#endif // STRIP_CODE

    // recursively call function for all children
    for (auto joint: children_) {
        joint->forward_kinematics();
    }
}

//-----------------------------------------------------------------------------

const vec3 Joint_::get_global_translation() const {
    return vec3(global_[12], global_[13], global_[14]);
}

//=============================================================================
