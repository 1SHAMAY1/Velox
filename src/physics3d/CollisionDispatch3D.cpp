#include "CollisionDispatch3D.h"
#include <cmath>
#include <algorithm>
#include <vector>

namespace Velox {

    bool CollisionDispatch3D::Collide(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA, const PhysicalMaterial3DComponent* matA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB, const PhysicalMaterial3DComponent* matB,
        ContactManifold3D& outManifold
    ) {
        // Filter collision groups
        if (colA.GroupId >= 0 && colA.GroupId == colB.GroupId) {
            return false;
        }

        outManifold.Clear();
        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.isSensor = colA.IsSensor || colB.IsSensor;

        // Combine material properties
        Real fA = matA ? matA->StaticFriction : 0.5f;
        Real fB = matB ? matB->StaticFriction : 0.5f;
        outManifold.friction = std::sqrt(fA * fB);

        Real dfA = matA ? matA->DynamicFriction : 0.3f;
        Real dfB = matB ? matB->DynamicFriction : 0.3f;
        outManifold.dynamicFriction = std::sqrt(dfA * dfB);

        Real rA = matA ? matA->Restitution : 0.0f;
        Real rB = matB ? matB->Restitution : 0.0f;
        outManifold.restitution = std::max(rA, rB);

        // Dispatch based on shape types
        if (colA.Type == Collider3DType::Sphere && colB.Type == Collider3DType::Sphere) {
            return TestSphereSphere(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Sphere && colB.Type == Collider3DType::Plane) {
            return TestSpherePlane(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Plane && colB.Type == Collider3DType::Sphere) {
            bool hit = TestSpherePlane(entityB, colB, transB, entityA, colA, transA, outManifold);
            if (hit) {
                outManifold.Flip();
            }
            return hit;
        }
        if (colA.Type == Collider3DType::Sphere && colB.Type == Collider3DType::Box) {
            return TestSphereBox(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Box && colB.Type == Collider3DType::Sphere) {
            bool hit = TestSphereBox(entityB, colB, transB, entityA, colA, transA, outManifold);
            if (hit) {
                outManifold.Flip();
            }
            return hit;
        }
        if (colA.Type == Collider3DType::Box && colB.Type == Collider3DType::Plane) {
            return TestBoxPlane(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Plane && colB.Type == Collider3DType::Box) {
            bool hit = TestBoxPlane(entityB, colB, transB, entityA, colA, transA, outManifold);
            if (hit) {
                outManifold.Flip();
            }
            return hit;
        }
        if (colA.Type == Collider3DType::Box && colB.Type == Collider3DType::Box) {
            return TestBoxBox(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Sphere && colB.Type == Collider3DType::Capsule) {
            return TestSphereCapsule(entityA, colA, transA, entityB, colB, transB, outManifold);
        }
        if (colA.Type == Collider3DType::Capsule && colB.Type == Collider3DType::Sphere) {
            bool hit = TestSphereCapsule(entityB, colB, transB, entityA, colA, transA, outManifold);
            if (hit) {
                outManifold.Flip();
            }
            return hit;
        }
        if (colA.Type == Collider3DType::Capsule && colB.Type == Collider3DType::Capsule) {
            return TestCapsuleCapsule(entityA, colA, transA, entityB, colB, transB, outManifold);
        }

        // Fallback: General GJK + EPA for arbitrary convex geometries
        return GJK_EPA::TestConvexCollision(entityA, colA, transA, entityB, colB, transB, outManifold);
    }

    bool CollisionDispatch3D::TestSphereSphere(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 posA = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Vec3 posB = transB.Position + transB.Orientation.Rotate(colB.CenterOffset);

        Real radiusA = colA.Data.Radius * transA.Scale.x;
        Real radiusB = colB.Data.Radius * transB.Scale.x;
        Real totalRadius = radiusA + radiusB;

        Vec3 diff = posB - posA;
        Real distSq = diff.MagnitudeSquared();

        if (distSq >= totalRadius * totalRadius) {
            return false;
        }

        Real dist = std::sqrt(distSq);
        Vec3 normal = (dist > 1e-6f) ? diff / dist : Vec3(0, 1, 0);
        Real depth = totalRadius - dist;

        Vec3 ptA = posA + normal * radiusA;
        Vec3 ptB = posB - normal * radiusB;
        Vec3 contactPos = (ptA + ptB) * 0.5f;
        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = normal;
        outManifold.AddContactPoint(
            contactPos,
            transA.Orientation.Unrotate(ptA - transA.Position),
            transB.Orientation.Unrotate(ptB - transB.Position),
            depth
        );

        return true;
    }

    bool CollisionDispatch3D::TestSpherePlane(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 spherePos = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Real radius = colA.Data.Radius * transA.Scale.x;

        Quat planeRot = transB.Orientation * colB.OrientationOffset;
        Vec3 planeNormal = planeRot.Rotate(colB.Data.PlaneNormal).Normalized();
        Vec3 planePos = transB.Position + planeRot.Rotate(colB.CenterOffset);
        Real planeDist = planeNormal.Dot(planePos) + colB.Data.PlaneDistance;

        Real dist = planeNormal.Dot(spherePos) - planeDist;

        if (dist >= radius) {
            return false;
        }

        Real depth = radius - dist;
        Vec3 normal = -planeNormal; // From sphere to plane
        Vec3 ptA = spherePos - planeNormal * radius;
        Vec3 ptB = spherePos - planeNormal * dist;
        Vec3 contactPos = (ptA + ptB) * 0.5f;

        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = normal;
        outManifold.AddContactPoint(
            contactPos,
            transA.Orientation.Unrotate(ptA - transA.Position),
            transB.Orientation.Unrotate(ptB - transB.Position),
            depth
        );

        return true;
    }

    bool CollisionDispatch3D::TestSphereBox(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 spherePos = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Real radius = colA.Data.Radius * transA.Scale.x;

        Vec3 boxCenter = transB.Position + transB.Orientation.Rotate(colB.CenterOffset);
        Quat boxRot = transB.Orientation * colB.OrientationOffset;
        Vec3 boxHalfExtents = colB.Data.BoxHalfExtents * transB.Scale;

        // Transform sphere into box local space
        Vec3 localSphere = boxRot.Unrotate(spherePos - boxCenter);

        // Clamp to box bounds to find closest point
        Vec3 localClosest(
            std::clamp(localSphere.x, -boxHalfExtents.x, boxHalfExtents.x),
            std::clamp(localSphere.y, -boxHalfExtents.y, boxHalfExtents.y),
            std::clamp(localSphere.z, -boxHalfExtents.z, boxHalfExtents.z)
        );

        Vec3 localDiff = localSphere - localClosest;
        Real distSq = localDiff.MagnitudeSquared();

        if (distSq > radius * radius) {
            return false;
        }

        Real dist = std::sqrt(distSq);
        Vec3 localNormal;
        Real depth = 0.0f;

        if (dist > 1e-6f) {
            localNormal = -localDiff / dist; // From sphere to box
            depth = radius - dist;
        } else {
            // Sphere center is inside box: find minimum penetration face
            Vec3 distToFace(
                boxHalfExtents.x - std::abs(localSphere.x),
                boxHalfExtents.y - std::abs(localSphere.y),
                boxHalfExtents.z - std::abs(localSphere.z)
            );

            if (distToFace.x < distToFace.y && distToFace.x < distToFace.z) {
                localNormal = Vec3(localSphere.x >= 0 ? -1.0f : 1.0f, 0, 0);
                localClosest.x = (localSphere.x >= 0) ? boxHalfExtents.x : -boxHalfExtents.x;
                depth = radius + distToFace.x;
            } else if (distToFace.y < distToFace.z) {
                localNormal = Vec3(0, localSphere.y >= 0 ? -1.0f : 1.0f, 0);
                localClosest.y = (localSphere.y >= 0) ? boxHalfExtents.y : -boxHalfExtents.y;
                depth = radius + distToFace.y;
            } else {
                localNormal = Vec3(0, 0, localSphere.z >= 0 ? -1.0f : 1.0f);
                localClosest.z = (localSphere.z >= 0) ? boxHalfExtents.z : -boxHalfExtents.z;
                depth = radius + distToFace.z;
            }
        }

        Vec3 worldNormal = boxRot.Rotate(localNormal);
        Vec3 ptB = boxCenter + boxRot.Rotate(localClosest);
        Vec3 ptA = spherePos + worldNormal * radius;
        Vec3 contactPos = (ptA + ptB) * 0.5f;

        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = worldNormal;
        outManifold.AddContactPoint(
            contactPos,
            transA.Orientation.Unrotate(ptA - transA.Position),
            transB.Orientation.Unrotate(ptB - transB.Position),
            depth
        );

        return true;
    }

    bool CollisionDispatch3D::TestSphereCapsule(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 spherePos = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Real radiusA = colA.Data.Radius * transA.Scale.x;

        Vec3 capCenter = transB.Position + transB.Orientation.Rotate(colB.CenterOffset);
        Quat capRot = transB.Orientation * colB.OrientationOffset;
        Real capHalfH = colB.Data.HalfHeight * transB.Scale.y;
        Real radiusB = colB.Data.Radius * transB.Scale.x;

        Vec3 capTop = capCenter + capRot.Rotate(Vec3(0, capHalfH, 0));
        Vec3 capBot = capCenter + capRot.Rotate(Vec3(0, -capHalfH, 0));

        // Project spherePos onto capsule segment
        Vec3 seg = capTop - capBot;
        Real t = std::clamp((spherePos - capBot).Dot(seg) / seg.MagnitudeSquared(), 0.0f, 1.0f);
        Vec3 closestOnSeg = capBot + seg * t;

        Vec3 diff = closestOnSeg - spherePos;
        Real totalRadius = radiusA + radiusB;
        Real distSq = diff.MagnitudeSquared();

        if (distSq >= totalRadius * totalRadius) {
            return false;
        }

        Real dist = std::sqrt(distSq);
        Vec3 normal = (dist > 1e-6f) ? diff / dist : Vec3(0, 1, 0);
        Real depth = totalRadius - dist;

        Vec3 ptA = spherePos + normal * radiusA;
        Vec3 ptB = closestOnSeg - normal * radiusB;
        Vec3 contactPos = (ptA + ptB) * 0.5f;
        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = normal;
        outManifold.AddContactPoint(
            contactPos,
            transA.Orientation.Unrotate(ptA - transA.Position),
            transB.Orientation.Unrotate(ptB - transB.Position),
            depth
        );

        return true;
    }

    bool CollisionDispatch3D::TestCapsuleCapsule(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 centerA = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Quat rotA = transA.Orientation * colA.OrientationOffset;
        Real hA = colA.Data.HalfHeight * transA.Scale.y;
        Real rA = colA.Data.Radius * transA.Scale.x;
        Vec3 a0 = centerA - rotA.Rotate(Vec3(0, hA, 0));
        Vec3 a1 = centerA + rotA.Rotate(Vec3(0, hA, 0));

        Vec3 centerB = transB.Position + transB.Orientation.Rotate(colB.CenterOffset);
        Quat rotB = transB.Orientation * colB.OrientationOffset;
        Real hB = colB.Data.HalfHeight * transB.Scale.y;
        Real rB = colB.Data.Radius * transB.Scale.x;
        Vec3 b0 = centerB - rotB.Rotate(Vec3(0, hB, 0));
        Vec3 b1 = centerB + rotB.Rotate(Vec3(0, hB, 0));

        // Shortest distance between line segments a0-a1 and b0-b1
        Vec3 da = a1 - a0;
        Vec3 db = b1 - b0;
        Vec3 r = a0 - b0;
        Real a = da.Dot(da);
        Real e = db.Dot(db);
        Real f = db.Dot(r);

        Real s = 0.0f, t = 0.0f;
        Real c = da.Dot(r);
        Real b = da.Dot(db);
        Real denom = a * e - b * b;

        if (denom != 0.0f) {
            s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
        } else {
            s = 0.0f;
        }

        t = (b * s + f) / e;
        if (t < 0.0f) {
            t = 0.0f;
            s = std::clamp(-c / a, 0.0f, 1.0f);
        } else if (t > 1.0f) {
            t = 1.0f;
            s = std::clamp((b - c) / a, 0.0f, 1.0f);
        }

        Vec3 ptA = a0 + da * s;
        Vec3 ptB = b0 + db * t;

        Vec3 diff = ptB - ptA;
        Real totalR = rA + rB;
        Real distSq = diff.MagnitudeSquared();

        if (distSq >= totalR * totalR) return false;

        Real dist = std::sqrt(distSq);
        Vec3 normal = (dist > 1e-6f) ? diff / dist : Vec3(0, 1, 0);
        Real depth = totalR - dist;

        Vec3 anchorA = ptA + normal * rA;
        Vec3 anchorB = ptB - normal * rB;
        Vec3 pos = (anchorA + anchorB) * 0.5f;
        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = normal;
        outManifold.AddContactPoint(
            pos,
            transA.Orientation.Unrotate(anchorA - transA.Position),
            transB.Orientation.Unrotate(anchorB - transB.Position),
            depth
        );

        return true;
    }

    bool CollisionDispatch3D::TestBoxPlane(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        Vec3 boxCenter = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Quat boxRot = transA.Orientation * colA.OrientationOffset;
        Vec3 h = colA.Data.BoxHalfExtents * transA.Scale;

        Quat planeRot = transB.Orientation * colB.OrientationOffset;
        Vec3 planeNormal = planeRot.Rotate(colB.Data.PlaneNormal).Normalized();
        Vec3 planePos = transB.Position + planeRot.Rotate(colB.CenterOffset);
        Real planeDist = planeNormal.Dot(planePos) + colB.Data.PlaneDistance;

        // Test all 8 corners of Box A
        Vec3 corners[8] = {
            boxCenter + boxRot.Rotate(Vec3(-h.x, -h.y, -h.z)),
            boxCenter + boxRot.Rotate(Vec3( h.x, -h.y, -h.z)),
            boxCenter + boxRot.Rotate(Vec3(-h.x,  h.y, -h.z)),
            boxCenter + boxRot.Rotate(Vec3( h.x,  h.y, -h.z)),
            boxCenter + boxRot.Rotate(Vec3(-h.x, -h.y,  h.z)),
            boxCenter + boxRot.Rotate(Vec3( h.x, -h.y,  h.z)),
            boxCenter + boxRot.Rotate(Vec3(-h.x,  h.y,  h.z)),
            boxCenter + boxRot.Rotate(Vec3( h.x,  h.y,  h.z))
        };

        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = -planeNormal; // Pointing from box to plane

        // Collect penetrating corners and keep up to 4 deepest
        struct CornerHit { Vec3 ptA; Vec3 ptB; Real depth; };
        CornerHit hits[8];
        int hitCount = 0;

        for (int i = 0; i < 8; ++i) {
            Real dist = planeNormal.Dot(corners[i]) - planeDist;
            if (dist < 0.0f) {
                Real depth = -dist;
                Vec3 ptA = corners[i];
                Vec3 ptB = corners[i] - planeNormal * dist;
                hits[hitCount++] = { ptA, ptB, depth };
            }
        }

        if (hitCount > 4) {
            std::sort(hits, hits + hitCount, [](const CornerHit& a, const CornerHit& b) {
                return a.depth > b.depth;
            });
            hitCount = 4;
        }

        for (int i = 0; i < hitCount; ++i) {
            Vec3 contactPos = (hits[i].ptA + hits[i].ptB) * 0.5f;
            outManifold.AddContactPoint(
                contactPos,
                transA.Orientation.Unrotate(hits[i].ptA - transA.Position),
                transB.Orientation.Unrotate(hits[i].ptB - transB.Position),
                hits[i].depth
            );
        }

        return outManifold.pointCount > 0;
    }

    // Stack-only Sutherland-Hodgman polygon clipping against a half-space:
    // Keeps points with (p - planeOrigin).Dot(planeNormal) >= 0
    static int ClipPolygonToPlane(
        const Vec3* inVerts, int inCount,
        const Vec3& planeOrigin, const Vec3& planeNormal,
        Vec3* outVerts
    ) {
        if (inCount <= 0) return 0;
        int outCount = 0;
        Vec3 prev = inVerts[inCount - 1];
        Real prevDist = (prev - planeOrigin).Dot(planeNormal);

        const Real clipEps = -1e-5f;
        for (int i = 0; i < inCount; ++i) {
            Vec3 curr = inVerts[i];
            Real currDist = (curr - planeOrigin).Dot(planeNormal);

            if (currDist >= clipEps) {
                if (prevDist < clipEps) {
                    Real denom = prevDist - currDist;
                    Real t = (std::abs(denom) > 1e-7f) ? (prevDist / denom) : 0.0f;
                    if (outCount < 8) outVerts[outCount++] = prev + (curr - prev) * std::clamp(t, 0.0f, 1.0f);
                }
                if (outCount < 8) outVerts[outCount++] = curr;
            } else if (prevDist >= clipEps) {
                Real denom = prevDist - currDist;
                Real t = (std::abs(denom) > 1e-7f) ? (prevDist / denom) : 0.0f;
                if (outCount < 8) outVerts[outCount++] = prev + (curr - prev) * std::clamp(t, 0.0f, 1.0f);
            }

            prev = curr;
            prevDist = currDist;
        }
        return outCount;
    }

    // Closest points between two 3D line segments (p1..q1) and (p2..q2)
    static void ClosestPointsSegments(
        const Vec3& p1, const Vec3& q1,
        const Vec3& p2, const Vec3& q2,
        Vec3& c1, Vec3& c2
    ) {
        Vec3 d1 = q1 - p1;
        Vec3 d2 = q2 - p2;
        Vec3 r = p1 - p2;
        Real a = d1.Dot(d1);
        Real e = d2.Dot(d2);
        Real f = d2.Dot(r);

        Real s = 0.0f, t = 0.0f;
        if (a <= 1e-7f && e <= 1e-7f) {
            c1 = p1; c2 = p2; return;
        }
        if (a <= 1e-7f) {
            s = 0.0f;
            t = std::clamp(f / e, 0.0f, 1.0f);
        } else {
            Real c = d1.Dot(r);
            if (e <= 1e-7f) {
                t = 0.0f;
                s = std::clamp(-c / a, 0.0f, 1.0f);
            } else {
                Real b = d1.Dot(d2);
                Real denom = a * e - b * b;
                if (denom != 0.0f) {
                    s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
                } else {
                    s = 0.0f;
                }
                t = (b * s + f) / e;
                if (t < 0.0f) {
                    t = 0.0f;
                    s = std::clamp(-c / a, 0.0f, 1.0f);
                } else if (t > 1.0f) {
                    t = 1.0f;
                    s = std::clamp((b - c) / a, 0.0f, 1.0f);
                }
            }
        }
        c1 = p1 + d1 * s;
        c2 = p2 + d2 * t;
    }

    bool CollisionDispatch3D::TestBoxBox(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        // High-precision 3D SAT + Zero-Allocation Sutherland-Hodgman Face Clipping
        Vec3 cA = transA.Position + transA.Orientation.Rotate(colA.CenterOffset);
        Quat rotA = transA.Orientation * colA.OrientationOffset;
        Mat3 rA = rotA.ToRotationMatrix();
        Vec3 hA = colA.Data.BoxHalfExtents * transA.Scale;

        Vec3 cB = transB.Position + transB.Orientation.Rotate(colB.CenterOffset);
        Quat rotB = transB.Orientation * colB.OrientationOffset;
        Mat3 rB = rotB.ToRotationMatrix();
        Vec3 hB = colB.Data.BoxHalfExtents * transB.Scale;

        Vec3 d = cB - cA;

        // Rotation matrix expressing B in A's coordinate frame
        Mat3 R;
        Mat3 AbsR;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                R.m[i][j] = rA.GetColumn(i).Dot(rB.GetColumn(j));
                AbsR.m[i][j] = std::abs(R.m[i][j]) + 1e-5f;
            }
        }

        Vec3 t(d.Dot(rA.GetColumn(0)), d.Dot(rA.GetColumn(1)), d.Dot(rA.GetColumn(2)));

        Real minPenetration = std::numeric_limits<Real>::max();
        int bestAxisIdx = -1;
        Vec3 bestAxis = Vec3(0, 1, 0);

        // 0..2: Test 3 face axes of A
        for (int i = 0; i < 3; ++i) {
            Real ra = hA[i];
            Real rb = hB[0] * AbsR.m[i][0] + hB[1] * AbsR.m[i][1] + hB[2] * AbsR.m[i][2];
            Real pen = (ra + rb) - std::abs(t[i]);
            if (pen <= 0.0f) return false;
            if (pen < minPenetration) {
                minPenetration = pen;
                bestAxisIdx = i;
                bestAxis = rA.GetColumn(i) * (t[i] < 0.0f ? -1.0f : 1.0f);
            }
        }

        // 3..5: Test 3 face axes of B
        for (int i = 0; i < 3; ++i) {
            Real ra = hA[0] * AbsR.m[0][i] + hA[1] * AbsR.m[1][i] + hA[2] * AbsR.m[2][i];
            Real rb = hB[i];
            Real projT = t[0] * R.m[0][i] + t[1] * R.m[1][i] + t[2] * R.m[2][i];
            Real pen = (ra + rb) - std::abs(projT);
            if (pen <= 0.0f) return false;
            if (pen < minPenetration - 1e-4f) {
                minPenetration = pen;
                bestAxisIdx = 3 + i;
                bestAxis = rB.GetColumn(i) * (projT < 0.0f ? -1.0f : 1.0f);
            }
        }

        // 6..14: Test 9 edge-edge cross products (normalized penetration with face bias)
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
                int j1 = (j + 1) % 3, j2 = (j + 2) % 3;

                Real ra = hA[i1] * AbsR.m[i2][j] + hA[i2] * AbsR.m[i1][j];
                Real rb = hB[j1] * AbsR.m[i][j2] + hB[j2] * AbsR.m[i][j1];
                Real projT = std::abs(t[i2] * R.m[i1][j] - t[i1] * R.m[i2][j]);
                Real pen = (ra + rb) - projT;
                if (pen <= 0.0f) return false;

                Vec3 rawAxis = rA.GetColumn(i).Cross(rB.GetColumn(j));
                Real lenSq = rawAxis.MagnitudeSquared();
                if (lenSq > 1e-4f) {
                    Real invLen = 1.0f / std::sqrt(lenSq);
                    Real truePen = pen * invLen;
                    if (truePen < minPenetration * 0.95f - 0.001f) {
                        minPenetration = truePen;
                        bestAxisIdx = 6 + i * 3 + j;
                        bestAxis = rawAxis * invLen;
                        if (bestAxis.Dot(d) < 0.0f) bestAxis = -bestAxis;
                    }
                }
            }
        }

        if (bestAxisIdx < 0) return false;

        // Guarantee normal strictly points A -> B
        if (bestAxis.Dot(d) < 0.0f) {
            bestAxis = -bestAxis;
        }
        outManifold.entityA = entityA;
        outManifold.entityB = entityB;
        outManifold.normal = bestAxis;

        // Edge-Edge Contact (axes 6..14)
        if (bestAxisIdx >= 6) {
            int i = (bestAxisIdx - 6) / 3;
            int j = (bestAxisIdx - 6) % 3;

            Vec3 ptEdgeA = cA;
            for (int k = 0; k < 3; ++k) {
                if (k != i) {
                    Real s = (rA.GetColumn(k).Dot(bestAxis) >= 0.0f) ? hA[k] : -hA[k];
                    ptEdgeA += rA.GetColumn(k) * s;
                }
            }
            Vec3 ptEdgeB = cB;
            for (int k = 0; k < 3; ++k) {
                if (k != j) {
                    Real s = (rB.GetColumn(k).Dot(bestAxis) >= 0.0f) ? -hB[k] : hB[k];
                    ptEdgeB += rB.GetColumn(k) * s;
                }
            }

            Vec3 uA = rA.GetColumn(i) * hA[i];
            Vec3 uB = rB.GetColumn(j) * hB[j];
            Vec3 c1, c2;
            ClosestPointsSegments(ptEdgeA - uA, ptEdgeA + uA, ptEdgeB - uB, ptEdgeB + uB, c1, c2);

            Vec3 mid = (c1 + c2) * 0.5f;
            Vec3 anchorA = mid + bestAxis * (minPenetration * 0.5f);
            Vec3 anchorB = mid - bestAxis * (minPenetration * 0.5f);
            outManifold.AddContactPoint(
                mid,
                transA.Orientation.Unrotate(anchorA - transA.Position),
                transB.Orientation.Unrotate(anchorB - transB.Position),
                minPenetration
            );
            return outManifold.pointCount > 0;
        }

        // Face-Face Contact (axes 0..5): Sutherland-Hodgman Clipping
        bool refIsA = (bestAxisIdx < 3);
        int refAxis = refIsA ? bestAxisIdx : (bestAxisIdx - 3);
        const Vec3& cRef = refIsA ? cA : cB;
        const Mat3& rRef = refIsA ? rA : rB;
        const Vec3& hRef = refIsA ? hA : hB;
        const Vec3& cInc = refIsA ? cB : cA;
        const Mat3& rInc = refIsA ? rB : rA;
        const Vec3& hInc = refIsA ? hB : hA;

        // Reference face outward normal (points from Reference toward Incident)
        Vec3 refNormal = refIsA ? bestAxis : -bestAxis;
        Vec3 refCenter = cRef + refNormal * hRef[refAxis];

        int a1 = (refAxis + 1) % 3;
        int a2 = (refAxis + 2) % 3;
        Vec3 u1 = rRef.GetColumn(a1);
        Vec3 u2 = rRef.GetColumn(a2);
        Real e1 = hRef[a1];
        Real e2 = hRef[a2];

        // Find incident face most anti-parallel to refNormal
        int incAxis = 0;
        Real maxAbsDot = -1.0f;
        Real incSign = 1.0f;
        for (int k = 0; k < 3; ++k) {
            Real dot = rInc.GetColumn(k).Dot(refNormal);
            Real absDot = std::abs(dot);
            if (absDot > maxAbsDot) {
                maxAbsDot = absDot;
                incAxis = k;
                incSign = (dot > 0.0f) ? -1.0f : 1.0f;
            }
        }

        int b1 = (incAxis + 1) % 3;
        int b2 = (incAxis + 2) % 3;
        Vec3 incCenter = cInc + rInc.GetColumn(incAxis) * (incSign * hInc[incAxis]);
        Vec3 v1 = rInc.GetColumn(b1) * hInc[b1];
        Vec3 v2 = rInc.GetColumn(b2) * hInc[b2];

        Vec3 buf0[8];
        Vec3 buf1[8];
        buf0[0] = incCenter - v1 - v2;
        buf0[1] = incCenter + v1 - v2;
        buf0[2] = incCenter + v1 + v2;
        buf0[3] = incCenter - v1 + v2;
        int count = 4;

        // Clip against the 4 side planes of the reference face
        count = ClipPolygonToPlane(buf0, count, refCenter + u1 * e1, -u1, buf1);
        count = ClipPolygonToPlane(buf1, count, refCenter - u1 * e1,  u1, buf0);
        count = ClipPolygonToPlane(buf0, count, refCenter + u2 * e2, -u2, buf1);
        count = ClipPolygonToPlane(buf1, count, refCenter - u2 * e2,  u2, buf0);

        // Keep vertices behind the reference face
        struct ClipContact { Vec3 ptInc; Real depth; };
        ClipContact candidates[8];
        int candCount = 0;
        for (int i = 0; i < count; ++i) {
            Real sep = (buf0[i] - refCenter).Dot(refNormal);
            if (sep < 0.0f) {
                candidates[candCount++] = { buf0[i], -sep };
            }
        }

        if (candCount == 0) {
            Vec3 mid = (cA + cB) * 0.5f;
            Vec3 anchorA = mid + bestAxis * (minPenetration * 0.5f);
            Vec3 anchorB = mid - bestAxis * (minPenetration * 0.5f);
            outManifold.AddContactPoint(
                mid,
                transA.Orientation.Unrotate(anchorA - transA.Position),
                transB.Orientation.Unrotate(anchorB - transB.Position),
                minPenetration
            );
            return outManifold.pointCount > 0;
        }

        // Reduce to at most 4 well-spread points if > 4 candidates
        int selected[4];
        int selCount = 0;
        if (candCount <= 4) {
            for (int i = 0; i < candCount; ++i) selected[selCount++] = i;
        } else {
            // 1. Deepest point
            int i0 = 0;
            for (int i = 1; i < candCount; ++i) {
                if (candidates[i].depth > candidates[i0].depth) i0 = i;
            }
            // 2. Farthest from i0
            int i1 = (i0 == 0) ? 1 : 0;
            Real maxDistSq = -1.0f;
            for (int i = 0; i < candCount; ++i) {
                if (i == i0) continue;
                Real dSq = (candidates[i].ptInc - candidates[i0].ptInc).MagnitudeSquared();
                if (dSq > maxDistSq) { maxDistSq = dSq; i1 = i; }
            }
            // 3. Max triangle area with (i0, i1)
            int i2 = -1;
            Real maxAreaSq = -1.0f;
            Vec3 e01 = candidates[i1].ptInc - candidates[i0].ptInc;
            for (int i = 0; i < candCount; ++i) {
                if (i == i0 || i == i1) continue;
                Real areaSq = e01.Cross(candidates[i].ptInc - candidates[i0].ptInc).MagnitudeSquared();
                if (areaSq > maxAreaSq) { maxAreaSq = areaSq; i2 = i; }
            }
            // 4. Max quad spread (farthest from triangle / max sum area)
            int i3 = -1;
            Real bestMetric = -1.0f;
            Vec3 triN = e01.Cross(candidates[i2].ptInc - candidates[i0].ptInc);
            for (int i = 0; i < candCount; ++i) {
                if (i == i0 || i == i1 || i == i2) continue;
                Vec3 p = candidates[i].ptInc;
                Real a1s = (candidates[i1].ptInc - candidates[i0].ptInc).Cross(p - candidates[i0].ptInc).Magnitude();
                Real a2s = (candidates[i2].ptInc - candidates[i1].ptInc).Cross(p - candidates[i1].ptInc).Magnitude();
                Real a3s = (candidates[i0].ptInc - candidates[i2].ptInc).Cross(p - candidates[i2].ptInc).Magnitude();
                Real metric = a1s + a2s + a3s + candidates[i].depth * 0.1f;
                if (triN.MagnitudeSquared() > 1e-8f) {
                    if (metric > bestMetric) { bestMetric = metric; i3 = i; }
                } else if (metric > bestMetric) {
                    bestMetric = metric; i3 = i;
                }
            }
            selected[0] = i0; selected[1] = i1; selected[2] = i2; selected[3] = i3;
            selCount = 4;
        }

        for (int s = 0; s < selCount; ++s) {
            const ClipContact& cc = candidates[selected[s]];
            Vec3 ptInc = cc.ptInc;
            Vec3 ptRef = ptInc + refNormal * cc.depth;
            Vec3 ptA = refIsA ? ptRef : ptInc;
            Vec3 ptB = refIsA ? ptInc : ptRef;
            Vec3 contactPos = (ptA + ptB) * 0.5f;
            outManifold.AddContactPoint(
                contactPos,
                transA.Orientation.Unrotate(ptA - transA.Position),
                transB.Orientation.Unrotate(ptB - transB.Position),
                cc.depth
            );
        }

        return outManifold.pointCount > 0;
    }

}
