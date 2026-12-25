#include "GJK_EPA.h"
#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>

namespace Velox {

    Vec3 GJK_EPA::GetSupportPoint(const Collider3DComponent& col, const Transform3DComponent& trans, const Vec3& dir) {
        Vec3 worldCenter = trans.Position + trans.Orientation.Rotate(col.CenterOffset);

        if (col.Type == Collider3DType::Sphere) {
            Vec3 ndir = dir.Normalized();
            return worldCenter + ndir * (col.Data.Radius * trans.Scale.x);
        }

        Quat worldRot = trans.Orientation * col.OrientationOffset;
        Vec3 localDir = worldRot.Unrotate(dir);

        if (col.Type == Collider3DType::Box) {
            Vec3 h = col.Data.BoxHalfExtents * trans.Scale;
            Vec3 localPoint(
                (localDir.x >= 0.0f) ? h.x : -h.x,
                (localDir.y >= 0.0f) ? h.y : -h.y,
                (localDir.z >= 0.0f) ? h.z : -h.z
            );
            return worldCenter + worldRot.Rotate(localPoint);
        }

        if (col.Type == Collider3DType::Capsule) {
            Real halfH = col.Data.HalfHeight * trans.Scale.y;
            Vec3 topSegment = worldCenter + worldRot.Rotate(Vec3(0, halfH, 0));
            Vec3 botSegment = worldCenter + worldRot.Rotate(Vec3(0, -halfH, 0));
            Vec3 base = (topSegment.Dot(dir) > botSegment.Dot(dir)) ? topSegment : botSegment;
            return base + dir.Normalized() * (col.Data.Radius * trans.Scale.x);
        }

        if (col.Type == Collider3DType::Cylinder) {
            Real halfH = col.Data.HalfHeight * trans.Scale.y;
            Real radius = col.Data.Radius * trans.Scale.x;
            Real signY = (localDir.y >= 0.0f) ? 1.0f : -1.0f;
            Vec3 planarDir(localDir.x, 0.0f, localDir.z);
            Vec3 localPoint = planarDir.Normalized() * radius + Vec3(0, signY * halfH, 0);
            return worldCenter + worldRot.Rotate(localPoint);
        }

        if (col.Type == Collider3DType::ConvexMesh && !col.Vertices.empty()) {
            Real maxDot = -std::numeric_limits<Real>::max();
            Vec3 bestPoint = col.Vertices[0];
            for (const auto& v : col.Vertices) {
                Real d = v.Dot(localDir);
                if (d > maxDot) {
                    maxDot = d;
                    bestPoint = v;
                }
            }
            return worldCenter + worldRot.Rotate(bestPoint * trans.Scale);
        }

        // Default point
        return worldCenter;
    }

    GJKSupportPoint GJK_EPA::GetMinkowskiSupport(
        const Collider3DComponent& colA, const Transform3DComponent& transA,
        const Collider3DComponent& colB, const Transform3DComponent& transB,
        const Vec3& dir
    ) {
        GJKSupportPoint p;
        p.pointA = GetSupportPoint(colA, transA, dir);
        p.pointB = GetSupportPoint(colB, transB, -dir);
        p.v = p.pointA - p.pointB;
        return p;
    }

    bool GJK_EPA::DoLine(GJKSimplex& simplex, Vec3& dir) {
        const GJKSupportPoint& a = simplex.points[0];
        const GJKSupportPoint& b = simplex.points[1];

        Vec3 ab = b.v - a.v;
        Vec3 ao = -a.v;

        if (ab.Dot(ao) > 0.0f) {
            dir = ab.Cross(ao).Cross(ab);
            if (dir.MagnitudeSquared() < 1e-6f) {
                dir = Vec3(-ab.y, ab.x, ab.z); // Arbitrary perpendicular
            }
        } else {
            simplex.Set(a);
            dir = ao;
        }
        return false;
    }

    bool GJK_EPA::DoTriangle(GJKSimplex& simplex, Vec3& dir) {
        const GJKSupportPoint& a = simplex.points[0];
        const GJKSupportPoint& b = simplex.points[1];
        const GJKSupportPoint& c = simplex.points[2];

        Vec3 ab = b.v - a.v;
        Vec3 ac = c.v - a.v;
        Vec3 ao = -a.v;
        Vec3 abc = ab.Cross(ac);

        if (abc.Cross(ac).Dot(ao) > 0.0f) {
            if (ac.Dot(ao) > 0.0f) {
                simplex.Set(a, c);
                dir = ac.Cross(ao).Cross(ac);
            } else {
                return DoLine(simplex, dir);
            }
        } else {
            if (ab.Cross(abc).Dot(ao) > 0.0f) {
                return DoLine(simplex, dir);
            } else {
                if (abc.Dot(ao) > 0.0f) {
                    dir = abc;
                } else {
                    simplex.Set(a, c, b);
                    dir = -abc;
                }
            }
        }
        return false;
    }

    bool GJK_EPA::DoTetrahedron(GJKSimplex& simplex, Vec3& dir) {
        const GJKSupportPoint& a = simplex.points[0];
        const GJKSupportPoint& b = simplex.points[1];
        const GJKSupportPoint& c = simplex.points[2];
        const GJKSupportPoint& d = simplex.points[3];

        Vec3 ab = b.v - a.v;
        Vec3 ac = c.v - a.v;
        Vec3 ad = d.v - a.v;
        Vec3 ao = -a.v;

        Vec3 abc = ab.Cross(ac);
        Vec3 acd = ac.Cross(ad);
        Vec3 adb = ad.Cross(ab);

        if (abc.Dot(ao) > 0.0f) {
            simplex.Set(a, b, c);
            return DoTriangle(simplex, dir);
        }
        if (acd.Dot(ao) > 0.0f) {
            simplex.Set(a, c, d);
            return DoTriangle(simplex, dir);
        }
        if (adb.Dot(ao) > 0.0f) {
            simplex.Set(a, d, b);
            return DoTriangle(simplex, dir);
        }

        // Origin is enclosed inside the tetrahedron!
        return true;
    }

    bool GJK_EPA::UpdateSimplex(GJKSimplex& simplex, Vec3& dir) {
        switch (simplex.size) {
            case 2: return DoLine(simplex, dir);
            case 3: return DoTriangle(simplex, dir);
            case 4: return DoTetrahedron(simplex, dir);
            default: return false;
        }
    }

    bool GJK_EPA::Intersects(
        const Collider3DComponent& colA, const Transform3DComponent& transA,
        const Collider3DComponent& colB, const Transform3DComponent& transB,
        GJKSimplex& outSimplex
    ) {
        Vec3 dir = transB.Position - transA.Position;
        if (dir.MagnitudeSquared() < 1e-6f) dir = Vec3(1, 0, 0);

        outSimplex.Set(GetMinkowskiSupport(colA, transA, colB, transB, dir));
        dir = -outSimplex.points[0].v;

        for (int iter = 0; iter < 32; ++iter) {
            if (dir.MagnitudeSquared() < 1e-6f) return true; // Origin is hit exactly

            GJKSupportPoint p = GetMinkowskiSupport(colA, transA, colB, transB, dir);
            if (p.v.Dot(dir) < 0.0f) {
                return false; // Separating plane found
            }

            outSimplex.Push(p);
            if (UpdateSimplex(outSimplex, dir)) {
                return true; // Enclosed origin
            }
        }
        return false;
    }

    struct EPAFace {
        GJKSupportPoint a, b, c;
        Vec3 normal;
        Real distance;
    };

    bool GJK_EPA::RunEPA(
        const Collider3DComponent& colA, const Transform3DComponent& transA,
        const Collider3DComponent& colB, const Transform3DComponent& transB,
        GJKSimplex& simplex,
        Vec3& outNormal, Real& outDepth, Vec3& outPointA, Vec3& outPointB
    ) {
        if (simplex.size < 4) return false;

        std::vector<EPAFace> faces;
        auto AddFace = [&](const GJKSupportPoint& p0, const GJKSupportPoint& p1, const GJKSupportPoint& p2) {
            Vec3 n = (p1.v - p0.v).Cross(p2.v - p0.v).Normalized();
            Real d = n.Dot(p0.v);
            if (d < 0.0f) {
                n = -n;
                d = -d;
            }
            faces.push_back({p0, p1, p2, n, d});
        };

        AddFace(simplex.points[0], simplex.points[1], simplex.points[2]);
        AddFace(simplex.points[0], simplex.points[2], simplex.points[3]);
        AddFace(simplex.points[0], simplex.points[3], simplex.points[1]);
        AddFace(simplex.points[1], simplex.points[3], simplex.points[2]);

        EPAFace closestFace;

        for (int iter = 0; iter < 32; ++iter) {
            Real minDistance = std::numeric_limits<Real>::max();
            size_t minIndex = 0;

            for (size_t i = 0; i < faces.size(); ++i) {
                if (faces[i].distance < minDistance) {
                    minDistance = faces[i].distance;
                    minIndex = i;
                }
            }

            closestFace = faces[minIndex];
            GJKSupportPoint p = GetMinkowskiSupport(colA, transA, colB, transB, closestFace.normal);

            Real d = p.v.Dot(closestFace.normal);
            if (d - minDistance < 1e-4f) {
                break; // Convergence reached
            }

            // Remove faces visible to p and re-triangulate horizon
            std::vector<std::pair<GJKSupportPoint, GJKSupportPoint>> edges;
            auto AddEdge = [&](const GJKSupportPoint& e0, const GJKSupportPoint& e1) {
                for (auto it = edges.begin(); it != edges.end(); ++it) {
                    if ((it->first.v - e1.v).MagnitudeSquared() < 1e-6f &&
                        (it->second.v - e0.v).MagnitudeSquared() < 1e-6f) {
                        edges.erase(it);
                        return;
                    }
                }
                edges.push_back({e0, e1});
            };

            for (size_t i = 0; i < faces.size();) {
                if (faces[i].normal.Dot(p.v - faces[i].a.v) > 0.0f) {
                    AddEdge(faces[i].a, faces[i].b);
                    AddEdge(faces[i].b, faces[i].c);
                    AddEdge(faces[i].c, faces[i].a);
                    faces[i] = faces.back();
                    faces.pop_back();
                } else {
                    ++i;
                }
            }

            for (const auto& edge : edges) {
                AddFace(edge.first, edge.second, p);
            }
        }

        outNormal = closestFace.normal;
        outDepth = closestFace.distance;

        // Barycentric interpolation for contact points
        Vec3 pProj = outNormal * outDepth;
        Vec3 v0 = closestFace.b.v - closestFace.a.v;
        Vec3 v1 = closestFace.c.v - closestFace.a.v;
        Vec3 v2 = pProj - closestFace.a.v;

        Real d00 = v0.Dot(v0), d01 = v0.Dot(v1), d11 = v1.Dot(v1);
        Real d20 = v2.Dot(v0), d21 = v2.Dot(v1);
        Real denom = d00 * d11 - d01 * d01;

        Real v = (denom != 0.0f) ? (d11 * d20 - d01 * d21) / denom : 0.33f;
        Real w = (denom != 0.0f) ? (d00 * d21 - d01 * d20) / denom : 0.33f;
        Real u = 1.0f - v - w;

        outPointA = closestFace.a.pointA * u + closestFace.b.pointA * v + closestFace.c.pointA * w;
        outPointB = closestFace.a.pointB * u + closestFace.b.pointB * v + closestFace.c.pointB * w;

        return true;
    }

    bool GJK_EPA::TestConvexCollision(
        uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
        uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
        ContactManifold3D& outManifold
    ) {
        GJKSimplex simplex;
        if (!Intersects(colA, transA, colB, transB, simplex)) {
            return false;
        }

        Vec3 normal;
        Real depth = 0.0f;
        Vec3 ptA, ptB;

        if (RunEPA(colA, transA, colB, transB, simplex, normal, depth, ptA, ptB)) {
            if (depth <= 0.0f) return false;
            Vec3 d = transB.Position - transA.Position;
            if ((ptB - ptA).Dot(normal) > 0.0f) {
                normal = -normal;
            } else if ((ptB - ptA).MagnitudeSquared() < 1e-8f && normal.Dot(d) < 0.0f) {
                normal = -normal;
            }
            outManifold.entityA = entityA;
            outManifold.entityB = entityB;
            outManifold.normal = normal;
            Vec3 pos = (ptA + ptB) * 0.5f;
            outManifold.AddContactPoint(
                pos,
                transA.Orientation.Unrotate(ptA - transA.Position),
                transB.Orientation.Unrotate(ptB - transB.Position),
                depth
            );
            return outManifold.pointCount > 0;
        }
        return false;
    }

}
