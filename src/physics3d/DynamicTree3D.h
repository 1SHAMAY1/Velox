#pragma once

/**
 * @file DynamicTree3D.h
 * @brief Cache-aligned 3D Dynamic Bounding Volume Hierarchy (BVH) for broadphase queries and raycasts.
 */

#include "../math/Vec3.h"
#include "../math/AABB3D.h"
#include "../core/Containers.h"
#include <cstdint>
#include <algorithm>
#include <vector>

namespace Velox {

    struct DynamicTree3DNode {
        AABB3D aabb;
        uint32_t userData; ///< EntityID
        int32_t parent;
        int32_t left;
        int32_t right;
        int32_t height;

        bool IsLeaf() const { return left == -1; }
    };

    class DynamicTree3D {
    public:
        static constexpr int32_t NullNode = -1;

        DynamicTree3D(int32_t initialCapacity = 128)
            : m_root(NullNode), m_freeList(NullNode), m_nodeCount(0) {
            m_nodes.Reserve(initialCapacity);
            m_stack.Reserve(64);
            ExpandPool(initialCapacity);
        }

        int32_t InsertLeaf(uint32_t userData, const AABB3D& aabb) {
            int32_t leaf = AllocateNode();
            
            // Fat AABB Margin
            const Real margin = 0.05f;
            m_nodes[leaf].aabb = aabb;
            m_nodes[leaf].aabb.Expand(margin);
            m_nodes[leaf].userData = userData;
            m_nodes[leaf].height = 0;

            InsertLeafToTree(leaf);
            return leaf;
        }

        void RemoveLeaf(int32_t leaf) {
            if (leaf < 0 || leaf >= (int32_t)m_nodes.Size()) return;
            RemoveLeafFromTree(leaf);
            FreeNode(leaf);
        }

        bool MoveLeaf(int32_t leaf, const AABB3D& newAABB, const Vec3& displacement) {
            if (leaf < 0 || leaf >= (int32_t)m_nodes.Size()) return false;

            // If the fat AABB already contains the new AABB, skip re-insertion
            if (m_nodes[leaf].aabb.Contains(newAABB)) {
                return false;
            }

            RemoveLeafFromTree(leaf);

            // Expand by fat AABB margin + predictive displacement
            AABB3D fatAABB = newAABB;
            const Real margin = 0.05f;
            fatAABB.Expand(margin);

            Vec3 d = displacement * 2.0f;
            if (d.x < 0.0f) fatAABB.min.x += d.x; else fatAABB.max.x += d.x;
            if (d.y < 0.0f) fatAABB.min.y += d.y; else fatAABB.max.y += d.y;
            if (d.z < 0.0f) fatAABB.min.z += d.z; else fatAABB.max.z += d.z;

            m_nodes[leaf].aabb = fatAABB;
            InsertLeafToTree(leaf);
            return true;
        }

        uint32_t GetUserData(int32_t leaf) const {
            return m_nodes[leaf].userData;
        }

        const AABB3D& GetFatAABB(int32_t leaf) const {
            return m_nodes[leaf].aabb;
        }

        /// Overlap query using callback: bool(uint32_t entityID) -> true to continue, false to stop
        template <typename TCallback>
        void Query(const AABB3D& aabb, TCallback&& callback) const {
            if (m_root == NullNode) return;

            m_stack.Clear();
            m_stack.PushBack(m_root);

            while (!m_stack.IsEmpty()) {
                int32_t nodeId = m_stack[m_stack.Size() - 1];
                m_stack.PopBack();

                if (nodeId == NullNode) continue;
                const DynamicTree3DNode& node = m_nodes[nodeId];

                if (node.aabb.Overlaps(aabb)) {
                    if (node.IsLeaf()) {
                        bool proceed = callback(node.userData);
                        if (!proceed) return;
                    } else {
                        m_stack.PushBack(node.left);
                        m_stack.PushBack(node.right);
                    }
                }
            }
        }

        /// Raycast query: bool(uint32_t entityID, Real hitT)
        template <typename TCallback>
        void Raycast(const Vec3& origin, const Vec3& dir, Real maxDist, TCallback&& callback) const {
            if (m_root == NullNode) return;

            m_stack.Clear();
            m_stack.PushBack(m_root);

            Real currentMaxDist = maxDist;

            while (!m_stack.IsEmpty()) {
                int32_t nodeId = m_stack[m_stack.Size() - 1];
                m_stack.PopBack();

                if (nodeId == NullNode) continue;
                const DynamicTree3DNode& node = m_nodes[nodeId];

                Real hitT = 0.0f;
                if (node.aabb.Raycast(origin, dir, currentMaxDist, hitT)) {
                    if (node.IsLeaf()) {
                        Real fraction = callback(node.userData, hitT);
                        if (fraction < 0.0f) {
                            return; // Stop raycast
                        }
                        if (fraction < currentMaxDist) {
                            currentMaxDist = fraction; // Clip ray
                        }
                    } else {
                        m_stack.PushBack(node.left);
                        m_stack.PushBack(node.right);
                    }
                }
            }
        }

        int32_t GetNodeCount() const { return m_nodeCount; }
        int32_t GetRoot() const { return m_root; }

    private:
        int32_t AllocateNode() {
            if (m_freeList == NullNode) {
                ExpandPool((int32_t)m_nodes.Size() * 2);
            }
            int32_t nodeId = m_freeList;
            m_freeList = m_nodes[nodeId].parent;
            m_nodes[nodeId].parent = NullNode;
            m_nodes[nodeId].left = NullNode;
            m_nodes[nodeId].right = NullNode;
            m_nodes[nodeId].height = 0;
            m_nodes[nodeId].userData = 0;
            m_nodeCount++;
            return nodeId;
        }

        void FreeNode(int32_t nodeId) {
            m_nodes[nodeId].parent = m_freeList;
            m_nodes[nodeId].height = -1;
            m_freeList = nodeId;
            m_nodeCount--;
        }

        void ExpandPool(int32_t newCap) {
            int32_t oldCap = (int32_t)m_nodes.Size();
            m_nodes.Resize(newCap);
            for (int32_t i = oldCap; i < newCap - 1; ++i) {
                m_nodes[i].parent = i + 1;
                m_nodes[i].height = -1;
            }
            m_nodes[newCap - 1].parent = m_freeList;
            m_nodes[newCap - 1].height = -1;
            m_freeList = oldCap;
        }

        void InsertLeafToTree(int32_t leaf) {
            if (m_root == NullNode) {
                m_root = leaf;
                m_nodes[m_root].parent = NullNode;
                return;
            }

            // Find best sibling using Surface Area Heuristic (SAH)
            AABB3D leafAABB = m_nodes[leaf].aabb;
            int32_t index = m_root;

            while (!m_nodes[index].IsLeaf()) {
                int32_t left = m_nodes[index].left;
                int32_t right = m_nodes[index].right;

                Real area = m_nodes[index].aabb.SurfaceArea();
                AABB3D combined = AABB3D::Union(m_nodes[index].aabb, leafAABB);
                Real combinedArea = combined.SurfaceArea();

                Real cost = 2.0f * combinedArea;
                Real inheritanceCost = 2.0f * (combinedArea - area);

                // Cost of descending to left
                Real costLeft;
                if (m_nodes[left].IsLeaf()) {
                    costLeft = AABB3D::Union(m_nodes[left].aabb, leafAABB).SurfaceArea() + inheritanceCost;
                } else {
                    Real oldArea = m_nodes[left].aabb.SurfaceArea();
                    Real newArea = AABB3D::Union(m_nodes[left].aabb, leafAABB).SurfaceArea();
                    costLeft = (newArea - oldArea) + inheritanceCost;
                }

                // Cost of descending to right
                Real costRight;
                if (m_nodes[right].IsLeaf()) {
                    costRight = AABB3D::Union(m_nodes[right].aabb, leafAABB).SurfaceArea() + inheritanceCost;
                } else {
                    Real oldArea = m_nodes[right].aabb.SurfaceArea();
                    Real newArea = AABB3D::Union(m_nodes[right].aabb, leafAABB).SurfaceArea();
                    costRight = (newArea - oldArea) + inheritanceCost;
                }

                if (cost < costLeft && cost < costRight) break;

                index = (costLeft < costRight) ? left : right;
            }

            int32_t sibling = index;
            int32_t oldParent = m_nodes[sibling].parent;
            int32_t newParent = AllocateNode();

            m_nodes[newParent].parent = oldParent;
            m_nodes[newParent].userData = 0;
            m_nodes[newParent].aabb = AABB3D::Union(leafAABB, m_nodes[sibling].aabb);
            m_nodes[newParent].height = m_nodes[sibling].height + 1;

            if (oldParent != NullNode) {
                if (m_nodes[oldParent].left == sibling) {
                    m_nodes[oldParent].left = newParent;
                } else {
                    m_nodes[oldParent].right = newParent;
                }
                m_nodes[newParent].left = sibling;
                m_nodes[newParent].right = leaf;
                m_nodes[sibling].parent = newParent;
                m_nodes[leaf].parent = newParent;
            } else {
                m_nodes[newParent].left = sibling;
                m_nodes[newParent].right = leaf;
                m_nodes[sibling].parent = newParent;
                m_nodes[leaf].parent = newParent;
                m_root = newParent;
            }

            // Walk back up the tree refitting AABBs and balancing heights
            index = m_nodes[leaf].parent;
            while (index != NullNode) {
                index = Balance(index);

                int32_t left = m_nodes[index].left;
                int32_t right = m_nodes[index].right;

                m_nodes[index].height = 1 + std::max(m_nodes[left].height, m_nodes[right].height);
                m_nodes[index].aabb = AABB3D::Union(m_nodes[left].aabb, m_nodes[right].aabb);

                index = m_nodes[index].parent;
            }
        }

        void RemoveLeafFromTree(int32_t leaf) {
            if (leaf == m_root) {
                m_root = NullNode;
                return;
            }

            int32_t parent = m_nodes[leaf].parent;
            int32_t grandParent = m_nodes[parent].parent;
            int32_t sibling = (m_nodes[parent].left == leaf) ? m_nodes[parent].right : m_nodes[parent].left;

            if (grandParent != NullNode) {
                if (m_nodes[grandParent].left == parent) {
                    m_nodes[grandParent].left = sibling;
                } else {
                    m_nodes[grandParent].right = sibling;
                }
                m_nodes[sibling].parent = grandParent;
                FreeNode(parent);

                // Refit ancestors
                int32_t index = grandParent;
                while (index != NullNode) {
                    index = Balance(index);
                    int32_t left = m_nodes[index].left;
                    int32_t right = m_nodes[index].right;

                    m_nodes[index].aabb = AABB3D::Union(m_nodes[left].aabb, m_nodes[right].aabb);
                    m_nodes[index].height = 1 + std::max(m_nodes[left].height, m_nodes[right].height);

                    index = m_nodes[index].parent;
                }
            } else {
                m_root = sibling;
                m_nodes[sibling].parent = NullNode;
                FreeNode(parent);
            }
        }

        int32_t Balance(int32_t iA) {
            DynamicTree3DNode* A = &m_nodes[iA];
            if (A->IsLeaf() || A->height < 2) return iA;

            int32_t iB = A->left;
            int32_t iC = A->right;
            DynamicTree3DNode* B = &m_nodes[iB];
            DynamicTree3DNode* C = &m_nodes[iC];

            int32_t balance = C->height - B->height;

            // Rotate C up
            if (balance > 1) {
                int32_t iF = C->left;
                int32_t iG = C->right;
                DynamicTree3DNode* F = &m_nodes[iF];
                DynamicTree3DNode* G = &m_nodes[iG];

                // Swap A and C
                C->left = iA;
                C->parent = A->parent;
                A->parent = iC;

                if (C->parent != NullNode) {
                    if (m_nodes[C->parent].left == iA) m_nodes[C->parent].left = iC;
                    else m_nodes[C->parent].right = iC;
                } else {
                    m_root = iC;
                }

                if (F->height > G->height) {
                    C->right = iF;
                    A->right = iG;
                    G->parent = iA;
                    A->aabb = AABB3D::Union(B->aabb, G->aabb);
                    C->aabb = AABB3D::Union(A->aabb, F->aabb);

                    A->height = 1 + std::max(B->height, G->height);
                    C->height = 1 + std::max(A->height, F->height);
                } else {
                    C->right = iG;
                    A->right = iF;
                    F->parent = iA;
                    A->aabb = AABB3D::Union(B->aabb, F->aabb);
                    C->aabb = AABB3D::Union(A->aabb, G->aabb);

                    A->height = 1 + std::max(B->height, F->height);
                    C->height = 1 + std::max(A->height, G->height);
                }
                return iC;
            }

            // Rotate B up
            if (balance < -1) {
                int32_t iD = B->left;
                int32_t iE = B->right;
                DynamicTree3DNode* D = &m_nodes[iD];
                DynamicTree3DNode* E = &m_nodes[iE];

                B->left = iA;
                B->parent = A->parent;
                A->parent = iB;

                if (B->parent != NullNode) {
                    if (m_nodes[B->parent].left == iA) m_nodes[B->parent].left = iB;
                    else m_nodes[B->parent].right = iB;
                } else {
                    m_root = iB;
                }

                if (D->height > E->height) {
                    B->right = iD;
                    A->left = iE;
                    E->parent = iA;
                    A->aabb = AABB3D::Union(C->aabb, E->aabb);
                    B->aabb = AABB3D::Union(A->aabb, D->aabb);

                    A->height = 1 + std::max(C->height, E->height);
                    B->height = 1 + std::max(A->height, D->height);
                } else {
                    B->right = iE;
                    A->left = iD;
                    D->parent = iA;
                    A->aabb = AABB3D::Union(C->aabb, D->aabb);
                    B->aabb = AABB3D::Union(A->aabb, E->aabb);

                    A->height = 1 + std::max(C->height, D->height);
                    B->height = 1 + std::max(A->height, E->height);
                }
                return iB;
            }

            return iA;
        }

        PodVector<DynamicTree3DNode> m_nodes;
        mutable PodVector<int32_t> m_stack;
        int32_t m_root;
        int32_t m_freeList;
        int32_t m_nodeCount;
    };

}
