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

// forward declaration
class Skeleton;

//== CLASS DEFINITION =========================================================

//== CLASS DEFINITION =========================================================

/** The Animation class can load an animation and use it to animate a skeleton.
 An animation is represented as a vector of postures, which are represented
 by the internal Posture class.
 Through the virtual function Skeleton::update() the forward kinematics and
 (if Skeleton indeed represents a Character) skinning is triggered.
 \sa Skeleton
 \sa Character
 \sa Posture
*/
class Animation
{
public:
    /// construct with target skeleton or a Character
    Animation(Skeleton &skeleton);

    /// load animation from file
    bool load(const char *filename);

    /// step forward by s frames in the animation
    void step(unsigned int s = 1);

    /// is animation empty?
    bool empty() const { return postures.empty(); }

private:
    /// Postures stores the current posture of the skeleton
    struct Posture
    {
        /// vector of local joint transformation
        std::vector<mat4> local_transform;
        /// 3D position of root joint
        vec3 root_translation;
    };

    /// update skeleton with posture of current frame
    void update_posture();

private:
    /// reference to the skeleton on which the animation is played
    Skeleton &skeleton_;

    /// vector of postures storing the animation frames
    std::vector<Posture> postures;

    /// names of joints used in animation
    std::vector<std::string> joint_names;

    /// indices of joints (with respect to skeleton) used in the animation
    std::vector<int> joint_indices;

    /// current frame of the animation
    size_t posture_idx_;
};

//=============================================================================
