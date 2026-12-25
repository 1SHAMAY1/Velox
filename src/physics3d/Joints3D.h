#pragma once

/**
 * @file Joints3D.h
 * @brief 3D Constraint and Joint component definitions for Velox 3D physics.
 */

#include "../math/Vec3.h"
#include "../math/Quat.h"
#include <cstdint>

namespace Velox {

    enum class Joint3DType {
        BallAndSocket,  ///< Spherical joint (3 linear constraints, free rotation)
        Hinge,          ///< Revolute joint (3 linear + 2 angular constraints, 1 rotation axis)
        Slider,         ///< Prismatic joint (2 linear + 3 angular constraints, 1 translation axis)
        Distance,       ///< Distance constraint (1 linear distance constraint, compliant/rigid)
        Weld            ///< Fixed joint (6 constraints: 3 linear + 3 angular locked)
    };

    struct Joint3DComponent {
        Joint3DType Type = Joint3DType::BallAndSocket;
        uint32_t BodyA = 0;
        uint32_t BodyB = 0;

        // Local anchor points
        Vec3 LocalAnchorA = Vec3::Zero();
        Vec3 LocalAnchorB = Vec3::Zero();

        // Local constraint axes (for Hinge, Slider)
        Vec3 LocalAxisA = Vec3(0, 1, 0);
        Vec3 LocalAxisB = Vec3(0, 1, 0);

        // Distance joint parameter
        Real TargetDistance = 1.0f;
        Real Compliance = 0.0f; ///< 0 = completely rigid, > 0 = elastic spring

        // Angular / Linear limits
        bool EnableLimits = false;
        Real LowerLimit = -3.14159265f;
        Real UpperLimit = 3.14159265f;

        // Motor parameters
        bool EnableMotor = false;
        Real MotorSpeed = 0.0f;
        Real MaxMotorForce = 100.0f;

        // Internal XPBD accumulator
        Real LambdaPos = 0.0f;
        Real LambdaRot = 0.0f;
    };

}
