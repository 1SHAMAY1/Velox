#include "CCD.h"
#include <cmath>
#include <algorithm>

namespace Velox {

    TOIResult SweptCircleCircle(Vec2 pA, Vec2 vA, Real rA,
                                Vec2 pB, Vec2 vB, Real rB,
                                Real subDt) {
        Vec2 relP = pA - pB;
        Vec2 relV = vA - vB;
        Real rSum = rA + rB;

        Real a = relV.Dot(relV);
        if (a < 0.0001f) {
            Real distSqr = relP.MagnitudeSqr();
            if (distSqr < rSum * rSum) {
                return { true, 0.0f };
            }
            return { false, 0.0f };
        }

        Real b = 2.0f * relP.Dot(relV);
        Real c = relP.MagnitudeSqr() - rSum * rSum;

        if (c < 0.0f) {
            return { true, 0.0f };
        }

        Real disc = b * b - 4.0f * a * c;
        if (disc < 0.0f) {
            return { false, 0.0f };
        }

        Real t = (-b - std::sqrt(disc)) / (2.0f * a);
        if (t >= 0.0f && t <= subDt) {
            return { true, t };
        }

        return { false, 0.0f };
    }

    TOIResult SweptAABB(Vec2 minA, Vec2 maxA, Vec2 vA,
                        Vec2 minB, Vec2 maxB, Vec2 vB,
                        Real subDt) {
        Vec2 relV = vA - vB;
        Real tMin = 0.0f;
        Real tMax = subDt;

        // X axis
        if (relV.x != 0.0f) {
            Real t1 = (minB.x - maxA.x) / relV.x;
            Real t2 = (maxB.x - minA.x) / relV.x;
            tMin = std::max(tMin, std::min(t1, t2));
            tMax = std::min(tMax, std::max(t1, t2));
        } else {
            if (maxA.x < minB.x || maxB.x < minA.x) {
                return { false, 0.0f };
            }
        }

        // Y axis
        if (relV.y != 0.0f) {
            Real t1 = (minB.y - maxA.y) / relV.y;
            Real t2 = (maxB.y - minA.y) / relV.y;
            tMin = std::max(tMin, std::min(t1, t2));
            tMax = std::min(tMax, std::max(t1, t2));
        } else {
            if (maxA.y < minB.y || maxB.y < minA.y) {
                return { false, 0.0f };
            }
        }

        if (tMin <= tMax) {
            return { true, tMin };
        }

        return { false, 0.0f };
    }

    TOIResult SweptCircleBox(Vec2 circleP, Vec2 circleV, Real radius,
                             Vec2 boxP, Vec2 boxV, Vec2 boxHalfExtents, Real boxRotation,
                             Real subDt, Vec2& outNormal) {
        // Transform relative trajectory to Box Local Space
        Vec2 relV = circleV - boxV;
        Vec2 relP = circleP - boxP;

        Vec2 localP = relP.Rotate(-boxRotation);
        Vec2 localV = relV.Rotate(-boxRotation);

        // 1. Check if circle already overlaps the box at t = 0
        Vec2 clamped = {
            std::max(-boxHalfExtents.x, std::min(localP.x, boxHalfExtents.x)),
            std::max(-boxHalfExtents.y, std::min(localP.y, boxHalfExtents.y))
        };
        Vec2 diff0 = localP - clamped;
        Real dist0Sqr = diff0.MagnitudeSqr();
        if (dist0Sqr < radius * radius) {
            Vec2 localN;
            if (dist0Sqr > 1e-8f) {
                localN = diff0 * (1.0f / std::sqrt(dist0Sqr));
            } else {
                // Center is inside the box: push out along nearest face
                Real dx = boxHalfExtents.x - std::abs(localP.x);
                Real dy = boxHalfExtents.y - std::abs(localP.y);
                if (dx < dy) {
                    localN = (localP.x < 0.0f) ? Vec2(-1.0f, 0.0f) : Vec2(1.0f, 0.0f);
                } else {
                    localN = (localP.y < 0.0f) ? Vec2(0.0f, -1.0f) : Vec2(0.0f, 1.0f);
                }
            }
            outNormal = localN.Rotate(boxRotation);
            return { true, 0.0f };
        }

        // Exact rounded-box Minkowski sum test:
        // Test the 4 extruded face segments (Voronoi face regions) and 4 corner circles.
        Real bestT = subDt + 1.0f;
        Vec2 bestLocalN = {0.0f, 0.0f};
        bool hit = false;

        // 2. Test 4 face slabs (exact edge hits within [-hx, hx] or [-hy, hy])
        if (std::abs(localV.x) > 1e-6f) {
            // Left face (x = -hx - r, normal = (-1, 0))
            Real tL = (-boxHalfExtents.x - radius - localP.x) / localV.x;
            if (tL >= 0.0f && tL <= subDt && tL < bestT) {
                Real yAtT = localP.y + localV.y * tL;
                if (std::abs(yAtT) <= boxHalfExtents.y) {
                    bestT = tL;
                    bestLocalN = {-1.0f, 0.0f};
                    hit = true;
                }
            }
            // Right face (x = +hx + r, normal = (1, 0))
            Real tR = (boxHalfExtents.x + radius - localP.x) / localV.x;
            if (tR >= 0.0f && tR <= subDt && tR < bestT) {
                Real yAtT = localP.y + localV.y * tR;
                if (std::abs(yAtT) <= boxHalfExtents.y) {
                    bestT = tR;
                    bestLocalN = {1.0f, 0.0f};
                    hit = true;
                }
            }
        }
        if (std::abs(localV.y) > 1e-6f) {
            // Top face (y = -hy - r, normal = (0, -1))
            Real tT = (-boxHalfExtents.y - radius - localP.y) / localV.y;
            if (tT >= 0.0f && tT <= subDt && tT < bestT) {
                Real xAtT = localP.x + localV.x * tT;
                if (std::abs(xAtT) <= boxHalfExtents.x) {
                    bestT = tT;
                    bestLocalN = {0.0f, -1.0f};
                    hit = true;
                }
            }
            // Bottom face (y = +hy + r, normal = (0, 1))
            Real tB = (boxHalfExtents.y + radius - localP.y) / localV.y;
            if (tB >= 0.0f && tB <= subDt && tB < bestT) {
                Real xAtT = localP.x + localV.x * tB;
                if (std::abs(xAtT) <= boxHalfExtents.x) {
                    bestT = tB;
                    bestLocalN = {0.0f, 1.0f};
                    hit = true;
                }
            }
        }

        // 3. Test 4 corner circles of radius `radius`
        const Vec2 corners[4] = {
            {-boxHalfExtents.x, -boxHalfExtents.y},
            { boxHalfExtents.x, -boxHalfExtents.y},
            { boxHalfExtents.x,  boxHalfExtents.y},
            {-boxHalfExtents.x,  boxHalfExtents.y}
        };
        Real a = localV.Dot(localV);
        if (a > 1e-8f) {
            for (int i = 0; i < 4; ++i) {
                Vec2 dp = localP - corners[i];
                Real b = 2.0f * dp.Dot(localV);
                Real c = dp.MagnitudeSqr() - radius * radius;
                Real disc = b * b - 4.0f * a * c;
                if (disc < 0.0f) continue;
                Real t = (-b - std::sqrt(disc)) / (2.0f * a);
                if (t >= 0.0f && t <= subDt && t < bestT) {
                    Vec2 hitOffset = (localP + localV * t) - corners[i];
                    Real len = hitOffset.Magnitude();
                    bestT = t;
                    bestLocalN = (len > 1e-6f) ? (hitOffset * (1.0f / len)) : Vec2(0.0f, -1.0f);
                    hit = true;
                }
            }
        }

        if (hit) {
            outNormal = bestLocalN.Rotate(boxRotation);
            return { true, bestT };
        }

        return { false, 0.0f };
    }
}

