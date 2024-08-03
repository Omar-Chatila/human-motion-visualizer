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
#include <pmp/Shader.h>
using namespace pmp;

#include "Joint.h"

#include <vector>

//== CLASS DEFINITION =========================================================

/** Skeleton class for controlling a virtual character.
    It stores a vector of joints, which represent a tree through the joints'
    parent and children pointers. After setting local transformations per
    joint, the skeleton can compute the global transformations through its
    forward_kinematics() method.
    \sa Joint
*/
class Skeleton {
public:
    /// initial vertex coordinates
    std::vector<vec3> vertices_;

    /// constructor
    Skeleton();

    /// destructor
    virtual ~Skeleton();

    /// initialize joints
    void init();

    /// update forward kinematic with local axes matrices (see class Joint).
    void forward_kinematics();

    /// update skeleton (calls forward_kinematics()). will be overloaded by
    /// Character class.
    virtual void update() { forward_kinematics(); }

    /// size of the model
    float get_size() { return size_; }
    /// center of the model
    const vec3 &get_center() { return center_; }

    /// get joint from its index
    Joint_ *get_joint(int idx) const;

    /// get joint from its name
    Joint_ *get_joint(const char *joint_name) const;

    /// get joint index from its name
    int get_joint_idx(const char *joint_name) const;

    /// pick joint closest to 2D point p (mouse coordinate).
    /// returns the index of the selected joint.
    int pick_joint(const vec2 &coord2d, const mat4 &mvp);

    /// select a joint
    virtual void select_joint(int j);

    /// get selected joint index
    int selected_joint() const { return selected_joint_; }

    /// rotate joint around axis and angle
    void rotate_joint(unsigned int joint, vec3 axis, float angle);

    /// reset skeleton to initial posture
    void reset();

    /// reset skeleton to initial posture but leave effectors unchanged
    void reset_locals();

protected: // protected data: can be accessed by derived classes (i.e. Character
    // class)
    /// inverse kinematics also has to access these data
    friend class Inverse_kinematics;

    /// The root joint
    Joint_ *root_;

    /// joint pointers
    std::vector<Joint_ *> joints_;

    /// selected joint (for user interaction and weight visualization)
    int selected_joint_;

    /// size of the model
    float size_;
    /// center of the model
    vec3 center_;

private: // private data (OpenGL stuff)
    Shader shader_;
    GLuint vertex_array_;
    GLuint vertex_buffer_;
    GLuint color_buffer_;
};

//=============================================================================
