#pragma once

/**
 * @file JointSolver3D.h
 * @brief Sub-stepped XPBD solver routines for 3D joints and constraints.
 */

#include "Joints3D.h"
#include "Components3D.h"
#include "../core/VelcoxECS.h"

namespace Velox {

    class JointSolver3D {
    public:
        static void SolveJoint(EntityManager& em, Joint3DComponent& joint, Real dtSub);

    private:
        static void SolveDistance(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                  Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                  Joint3DComponent& joint, Real dtSub);

        static void SolveBallAndSocket(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                       Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                       Joint3DComponent& joint, Real dtSub);

        static void SolveHinge(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                               Transform3DComponent& tB, RigidBody3DComponent* rbB,
                               Joint3DComponent& joint, Real dtSub);

        static void SolveSlider(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                Joint3DComponent& joint, Real dtSub);

        static void SolveWeld(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                              Transform3DComponent& tB, RigidBody3DComponent* rbB,
                              Joint3DComponent& joint, Real dtSub);
    };

}
