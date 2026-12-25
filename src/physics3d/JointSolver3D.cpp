#include "JointSolver3D.h"
#include <cmath>
#include <algorithm>

namespace Velox {

    static inline Vec3 ClampAngularDelta(const Vec3& dTheta, Real maxDelta = 0.25f) {
        Real mag = dTheta.Magnitude();
        if (mag > maxDelta && mag > 1e-6f) {
            return dTheta * (maxDelta / mag);
        }
        return dTheta;
    }

    static inline void WakeConnectedBodies(RigidBody3DComponent* rbA, RigidBody3DComponent* rbB) {
        bool awakeA = rbA && !rbA->IsStatic && !rbA->IsSleeping;
        bool awakeB = rbB && !rbB->IsStatic && !rbB->IsSleeping;
        if (awakeA && rbB && !rbB->IsStatic && rbB->IsSleeping) {
            rbB->IsSleeping = false;
            rbB->SleepTimer = 0.0f;
        }
        if (awakeB && rbA && !rbA->IsStatic && rbA->IsSleeping) {
            rbA->IsSleeping = false;
            rbA->SleepTimer = 0.0f;
        }
    }

    void JointSolver3D::SolveJoint(EntityManager& em, Joint3DComponent& joint, Real dtSub) {
        if (!em.HasComponent<Transform3DComponent>(joint.BodyA) || !em.HasComponent<Transform3DComponent>(joint.BodyB)) {
            return;
        }

        auto& tA = em.GetComponent<Transform3DComponent>(joint.BodyA);
        auto& tB = em.GetComponent<Transform3DComponent>(joint.BodyB);
        auto* rbA = em.HasComponent<RigidBody3DComponent>(joint.BodyA) ? &em.GetComponent<RigidBody3DComponent>(joint.BodyA) : nullptr;
        auto* rbB = em.HasComponent<RigidBody3DComponent>(joint.BodyB) ? &em.GetComponent<RigidBody3DComponent>(joint.BodyB) : nullptr;

        WakeConnectedBodies(rbA, rbB);

        switch (joint.Type) {
            case Joint3DType::Distance:
                SolveDistance(tA, rbA, tB, rbB, joint, dtSub);
                break;
            case Joint3DType::BallAndSocket:
                SolveBallAndSocket(tA, rbA, tB, rbB, joint, dtSub);
                break;
            case Joint3DType::Hinge:
                SolveHinge(tA, rbA, tB, rbB, joint, dtSub);
                break;
            case Joint3DType::Slider:
                SolveSlider(tA, rbA, tB, rbB, joint, dtSub);
                break;
            case Joint3DType::Weld:
                SolveWeld(tA, rbA, tB, rbB, joint, dtSub);
                break;
        }
    }

    void JointSolver3D::SolveDistance(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                      Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                      Joint3DComponent& joint, Real dtSub) {
        Real invMassA = EffectiveInvMass(rbA);
        Real invMassB = EffectiveInvMass(rbB);
        if (invMassA == 0.0f && invMassB == 0.0f) return;

        Mat3 invIA = EffectiveInvInertia(rbA);
        Mat3 invIB = EffectiveInvInertia(rbB);

        Vec3 rA = tA.Orientation.Rotate(joint.LocalAnchorA);
        Vec3 rB = tB.Orientation.Rotate(joint.LocalAnchorB);
        Vec3 pA = tA.Position + rA;
        Vec3 pB = tB.Position + rB;

        Vec3 diff = pB - pA;
        Real currentDist = diff.Magnitude();
        if (currentDist < 1e-6f) return;

        Vec3 n = diff / currentDist;
        Real C = currentDist - joint.TargetDistance;

        Real alpha = joint.Compliance / (dtSub * dtSub);
        Vec3 rnA = rA.Cross(n);
        Vec3 rnB = rB.Cross(n);

        Real wA = invMassA + (invIA * rnA).Dot(rnA);
        Real wB = invMassB + (invIB * rnB).Dot(rnB);
        Real w = wA + wB + alpha;

        if (w > 1e-6f) {
            Real deltaLambda = -(C + alpha * joint.LambdaPos) / w;
            joint.LambdaPos += deltaLambda;
            Vec3 P = n * deltaLambda;

            if (invMassA > 0.0f) {
                tA.Position -= P * invMassA;
                if (rbA && !rbA->FixedRotation) {
                    Vec3 dThetaA = ClampAngularDelta(-(invIA * (rA.Cross(P))));
                    tA.Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, tA.Orientation.ToRotationMatrix());
                }
            }
            if (invMassB > 0.0f) {
                tB.Position += P * invMassB;
                if (rbB && !rbB->FixedRotation) {
                    Vec3 dThetaB = ClampAngularDelta(invIB * (rB.Cross(P)));
                    tB.Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, tB.Orientation.ToRotationMatrix());
                }
            }
        }
    }

    void JointSolver3D::SolveBallAndSocket(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                           Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                           Joint3DComponent& joint, Real dtSub) {
        (void)dtSub;
        Real invMassA = EffectiveInvMass(rbA);
        Real invMassB = EffectiveInvMass(rbB);
        if (invMassA == 0.0f && invMassB == 0.0f) return;

        Mat3 invIA = EffectiveInvInertia(rbA);
        Mat3 invIB = EffectiveInvInertia(rbB);

        Vec3 rA = tA.Orientation.Rotate(joint.LocalAnchorA);
        Vec3 rB = tB.Orientation.Rotate(joint.LocalAnchorB);
        Vec3 pA = tA.Position + rA;
        Vec3 pB = tB.Position + rB;

        Vec3 diff = pB - pA;
        Real dist = diff.Magnitude();
        if (dist < 1e-6f) return;

        Vec3 n = diff / dist;
        Real C = dist;

        Vec3 rnA = rA.Cross(n);
        Vec3 rnB = rB.Cross(n);

        Real wA = invMassA + (invIA * rnA).Dot(rnA);
        Real wB = invMassB + (invIB * rnB).Dot(rnB);
        Real w = wA + wB;

        if (w > 1e-6f) {
            Real deltaLambda = -C / w;
            joint.LambdaPos += deltaLambda;
            Vec3 P = n * deltaLambda;

            if (invMassA > 0.0f) {
                tA.Position -= P * invMassA;
                if (rbA && !rbA->FixedRotation) {
                    Vec3 dThetaA = ClampAngularDelta(-(invIA * (rA.Cross(P))));
                    tA.Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, tA.Orientation.ToRotationMatrix());
                }
            }
            if (invMassB > 0.0f) {
                tB.Position += P * invMassB;
                if (rbB && !rbB->FixedRotation) {
                    Vec3 dThetaB = ClampAngularDelta(invIB * (rB.Cross(P)));
                    tB.Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, tB.Orientation.ToRotationMatrix());
                }
            }
        }
    }

    void JointSolver3D::SolveHinge(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                  Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                  Joint3DComponent& joint, Real dtSub) {
        // 1. Solve positional BallAndSocket
        SolveBallAndSocket(tA, rbA, tB, rbB, joint, dtSub);

        // 2. Align rotation axes
        Real invMassA = EffectiveInvMass(rbA);
        Real invMassB = EffectiveInvMass(rbB);
        Mat3 invIA = EffectiveInvInertia(rbA);
        Mat3 invIB = EffectiveInvInertia(rbB);

        Vec3 axisA = tA.Orientation.Rotate(joint.LocalAxisA).Normalized();
        Vec3 axisB = tB.Orientation.Rotate(joint.LocalAxisB).Normalized();

        Vec3 rotCorrection = axisA.Cross(axisB);
        Real angleError = rotCorrection.Magnitude();

        if (angleError > 1e-5f) {
            Vec3 nRot = rotCorrection / angleError;
            Real wRotA = (invIA * nRot).Dot(nRot);
            Real wRotB = (invIB * nRot).Dot(nRot);
            Real wRot = wRotA + wRotB;

            if (wRot > 1e-6f) {
                Real deltaLambdaRot = -angleError / wRot;
                joint.LambdaRot += deltaLambdaRot;
                Vec3 torqueImpulse = nRot * deltaLambdaRot;

                if (invMassA > 0.0f && rbA && !rbA->FixedRotation) {
                    Vec3 dThetaA = ClampAngularDelta(-(invIA * torqueImpulse));
                    tA.Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, tA.Orientation.ToRotationMatrix());
                }
                if (invMassB > 0.0f && rbB && !rbB->FixedRotation) {
                    Vec3 dThetaB = ClampAngularDelta(invIB * torqueImpulse);
                    tB.Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, tB.Orientation.ToRotationMatrix());
                }
            }
        }
    }

    void JointSolver3D::SolveSlider(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                   Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                   Joint3DComponent& joint, Real dtSub) {
        Real invMassA = EffectiveInvMass(rbA);
        Real invMassB = EffectiveInvMass(rbB);
        if (invMassA == 0.0f && invMassB == 0.0f) return;

        Vec3 axis = tA.Orientation.Rotate(joint.LocalAxisA).Normalized();
        Vec3 rA = tA.Orientation.Rotate(joint.LocalAnchorA);
        Vec3 rB = tB.Orientation.Rotate(joint.LocalAnchorB);
        Vec3 pA = tA.Position + rA;
        Vec3 pB = tB.Position + rB;

        Vec3 diff = pB - pA;
        Vec3 perpDiff = diff - axis * diff.Dot(axis);
        Real perpDist = perpDiff.Magnitude();

        if (perpDist > 1e-5f) {
            Vec3 n = perpDiff / perpDist;
            Real w = invMassA + invMassB;
            if (w > 1e-6f) {
                Real deltaLambda = -perpDist / w;
                joint.LambdaPos += deltaLambda;
                Vec3 P = n * deltaLambda;
                if (invMassA > 0.0f) tA.Position -= P * invMassA;
                if (invMassB > 0.0f) tB.Position += P * invMassB;
            }
        }

        // Lock orientation
        SolveWeld(tA, rbA, tB, rbB, joint, dtSub);
    }

    void JointSolver3D::SolveWeld(Transform3DComponent& tA, RigidBody3DComponent* rbA,
                                 Transform3DComponent& tB, RigidBody3DComponent* rbB,
                                 Joint3DComponent& joint, Real dtSub) {
        // Linear lock
        SolveBallAndSocket(tA, rbA, tB, rbB, joint, dtSub);

        // Angular orientation lock
        Real invMassA = EffectiveInvMass(rbA);
        Real invMassB = EffectiveInvMass(rbB);
        Mat3 invIA = EffectiveInvInertia(rbA);
        Mat3 invIB = EffectiveInvInertia(rbB);

        Quat relRot = tB.Orientation * tA.Orientation.Conjugate();
        if (relRot.w < 0.0f) relRot = Quat(-relRot.w, -relRot.x, -relRot.y, -relRot.z);

        Vec3 rotError(relRot.x, relRot.y, relRot.z);
        Real rotLen = rotError.Magnitude();

        if (rotLen > 1e-5f) {
            Vec3 nRot = rotError / rotLen;
            Real wRotA = (invIA * nRot).Dot(nRot);
            Real wRotB = (invIB * nRot).Dot(nRot);
            Real wRot = wRotA + wRotB;

            if (wRot > 1e-6f) {
                Real deltaLambda = -(2.0f * rotLen) / wRot;
                joint.LambdaRot += deltaLambda;
                Vec3 torqueImpulse = nRot * deltaLambda;

                if (invMassA > 0.0f && rbA && !rbA->FixedRotation) {
                    Vec3 dThetaA = ClampAngularDelta(-(invIA * torqueImpulse));
                    tA.Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, tA.Orientation.ToRotationMatrix());
                }
                if (invMassB > 0.0f && rbB && !rbB->FixedRotation) {
                    Vec3 dThetaB = ClampAngularDelta(invIB * torqueImpulse);
                    tB.Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, tB.Orientation.ToRotationMatrix());
                }
            }
        }
    }

}
