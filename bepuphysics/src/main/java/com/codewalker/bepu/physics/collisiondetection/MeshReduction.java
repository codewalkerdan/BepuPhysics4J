package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.HashMap;

/**
 * Mesh boundary smoothing: removes or corrects triangle contacts whose normals would push a shape into a neighboring
 * triangle (e.g. catching on the internal edges of a flat floor). Port of BepuPhysics.CollisionDetection.MeshReduction
 * (the static ReduceManifolds and its helpers; the continuation itself is replaced by {@link CompoundCollisions}).
 * An instance holds reusable scratch (test triangles, vectors), so it is not thread safe; use one per thread.
 */
public final class MeshReduction {
    /** Added to a triangle contact's feature id when the contact normal is the triangle's face normal. */
    public static final int FACE_COLLISION_FLAG = 32768;
    /** Minimum dot product between the contact normal and the face normal for a contact to count as a face collision. */
    public static final float MINIMUM_DOT_FOR_FACE_COLLISION = 0.999999f;

    // Reused scratch: test triangles grow on demand and are refilled in place.
    private TestTriangle[] testTriangles = new TestTriangle[16];
    private final Matrix3x3 meshInverseOrientation = new Matrix3x3();
    private final Vector3 meshSpaceContact = new Vector3(), meshSpaceNormal = new Vector3();
    private final Vector3 contactQueryMin = new Vector3(), contactQueryMax = new Vector3();
    private final Vector3 scratch = new Vector3();
    private final HashMap<Integer, Integer> slotsByMeshIndex = new HashMap<>();
    private final IntList overlaps = new IntList(16);
    private final Triangle loaded = new Triangle();

    private TestTriangle testTriangle(int slot, Triangle triangle, int sourceChildIndex) {
        if (slot >= testTriangles.length)
            testTriangles = java.util.Arrays.copyOf(testTriangles, Math.max(slot + 1, testTriangles.length * 2));
        TestTriangle t = testTriangles[slot];
        if (t == null)
            t = testTriangles[slot] = new TestTriangle();
        t.set(triangle, sourceChildIndex);
        return t;
    }

    /** Port of MeshReduction.TestTriangle: a triangle's face and edge planes, in the mesh's local space. */
    private static final class TestTriangle {
        // Plane 0 is the face (through A), planes 1-3 the edges AB (through A), BC (through B) and CA (through C).
        final float[] anchorX = new float[4], anchorY = new float[4], anchorZ = new float[4];
        final float[] nx = new float[4], ny = new float[4], nz = new float[4];
        float distanceThreshold;
        int childIndex;
        boolean blocked;
        boolean forceDeletionOnBlock;
        final Vector3 correctedNormal = new Vector3();
        private final Vector3 ab = new Vector3(), bc = new Vector3(), ca = new Vector3(), n = new Vector3(), edgeNormal = new Vector3();

        void set(Triangle triangle, int sourceChildIndex) {
            Vector3 a = triangle.a, b = triangle.b, c = triangle.c;
            ab.sub(b, a);
            bc.sub(c, b);
            ca.sub(a, c);
            // The threshold scales with the triangle's size (and a little with its distance from the origin, for precision).
            distanceThreshold = 1e-3f * (float) Math.sqrt(Math.max(a.lengthSquared() * 1e-4f, Math.max(ab.lengthSquared(), ca.lengthSquared())));
            n.cross(ab, ca);
            setPlane(0, n, a);
            setPlane(1, edgeNormal.cross(n, ab), a);
            setPlane(2, edgeNormal.cross(n, bc), b);
            setPlane(3, edgeNormal.cross(n, ca), c);
            childIndex = sourceChildIndex;
            correctedNormal.setZero();
            blocked = false;
            forceDeletionOnBlock = true;
        }

        private void setPlane(int k, Vector3 normal, Vector3 anchor) {
            float inverseLength = 1f / normal.length();
            nx[k] = normal.x * inverseLength;
            ny[k] = normal.y * inverseLength;
            nz[k] = normal.z * inverseLength;
            anchorX[k] = anchor.x;
            anchorY[k] = anchor.y;
            anchorZ[k] = anchor.z;
        }
    }

    /** Port of MeshReduction.ComputeMeshSpaceContact: the deepest contact and the normal pointing into the mesh, in mesh space. */
    private void computeMeshSpaceContact(ConvexContactManifold manifold, Matrix3x3 inverseMeshOrientation, boolean requiresFlip,
                                         Vector3 meshSpaceContact, Vector3 meshSpaceNormal) {
        int deepestIndex = 0;
        float deepestDepth = manifold.contacts[0].depth;
        for (int j = 1; j < manifold.count; ++j) {
            float depth = manifold.contacts[j].depth;
            if (deepestDepth < depth) {
                deepestDepth = depth;
                deepestIndex = j;
            }
        }
        Vector3 offset = manifold.contacts[deepestIndex].offset;
        if (requiresFlip) {
            // The mesh is B: contacts are relative to A, and the normal points from the mesh to A.
            Matrix3x3.transform(scratch.sub(offset, manifold.offsetB), inverseMeshOrientation, meshSpaceContact);
            Matrix3x3.transform(scratch.set(manifold.normal).negate(), inverseMeshOrientation, meshSpaceNormal);
        } else {
            Matrix3x3.transform(offset, inverseMeshOrientation, meshSpaceContact);
            Matrix3x3.transform(manifold.normal, inverseMeshOrientation, meshSpaceNormal);
        }
    }

    /** Port of MeshReduction.ShouldBlockNormal: whether the triangle forbids a contact at the point with the given normal. */
    private static boolean shouldBlockNormal(TestTriangle triangle, Vector3 meshSpaceContact, Vector3 meshSpaceNormal) {
        float distance0 = planeDistance(triangle, 0, meshSpaceContact), distance1 = planeDistance(triangle, 1, meshSpaceContact);
        float distance2 = planeDistance(triangle, 2, meshSpaceContact), distance3 = planeDistance(triangle, 3, meshSpaceContact);
        // The contact must be on the triangle (within the threshold) to be blocked by it.
        if (Math.abs(distance0) <= triangle.distanceThreshold && distance1 <= triangle.distanceThreshold
                && distance2 <= triangle.distanceThreshold && distance3 <= triangle.distanceThreshold) {
            float negativeThreshold = triangle.distanceThreshold * -1e-2f;
            boolean onAB = distance1 >= negativeThreshold;
            boolean onBC = distance2 >= negativeThreshold;
            boolean onCA = distance3 >= negativeThreshold;
            float normalDot0 = planeDot(triangle, 0, meshSpaceNormal), normalDot1 = planeDot(triangle, 1, meshSpaceNormal);
            float normalDot2 = planeDot(triangle, 2, meshSpaceNormal), normalDot3 = planeDot(triangle, 3, meshSpaceNormal);
            // A normal on the back side of the triangle can't be blocked by it.
            if (normalDot0 > -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD)
                return false;
            if (!onAB && !onBC && !onCA) {
                // In the interior: any normal other than the face normal is blocked.
                return true;
            } else {
                // On an edge (or vertex): blocked only if the normal leans outward past an edge it is on, and not inward
                // past any of them.
                final float infringementEpsilon = 1e-6f;
                if ((onAB && normalDot1 > infringementEpsilon) || (onBC && normalDot2 > infringementEpsilon) || (onCA && normalDot3 > infringementEpsilon)) {
                    final float secondaryInfringementEpsilon = -1e-2f;
                    if ((!onAB || normalDot1 > secondaryInfringementEpsilon) && (!onBC || normalDot2 > secondaryInfringementEpsilon)
                            && (!onCA || normalDot3 > secondaryInfringementEpsilon)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    private static float planeDistance(TestTriangle triangle, int k, Vector3 point) {
        return (point.x - triangle.anchorX[k]) * triangle.nx[k] + (point.y - triangle.anchorY[k]) * triangle.ny[k]
                + (point.z - triangle.anchorZ[k]) * triangle.nz[k];
    }

    private static float planeDot(TestTriangle triangle, int k, Vector3 normal) {
        return triangle.nx[k] * normal.x + triangle.ny[k] * normal.y + triangle.nz[k] * normal.z;
    }

    /** Port of MeshReduction.TryApplyBlockToTriangle. */
    private void tryApplyBlockToTriangle(TestTriangle triangle, NonconvexReduction children, int start, Matrix3x3 meshOrientation, boolean requiresFlip) {
        if (!triangle.blocked)
            return;
        ConvexContactManifold manifold = children.get(start + triangle.childIndex).manifold;
        if (triangle.forceDeletionOnBlock) {
            manifold.count = 0;
        } else {
            // Speculative contacts on a corrected triangle would be misleading; only correct manifolds with real penetration.
            boolean manifoldHasPositiveDepth = false;
            for (int j = 0; j < manifold.count; ++j) {
                if (manifold.contacts[j].depth > 0) {
                    manifoldHasPositiveDepth = true;
                    break;
                }
            }
            if (manifoldHasPositiveDepth) {
                Vector3 corrected = requiresFlip ? scratch.set(triangle.correctedNormal) : scratch.set(triangle.correctedNormal).negate();
                Matrix3x3.transform(corrected, meshOrientation, manifold.normal);
            } else {
                manifold.count = 0;
            }
        }
    }

    private static void clearFaceFlags(ConvexContactManifold manifold) {
        for (int k = 0; k < manifold.count; ++k)
            manifold.contacts[k].featureId &= ~FACE_COLLISION_FLAG;
    }

    private static void block(TestTriangle source, TestTriangle target, boolean targetHasNoContacts) {
        source.blocked = true;
        source.correctedNormal.set(target.nx[0], target.ny[0], target.nz[0]);
        // A triangle blocked by a triangle that has no contacts of its own gets its normal corrected instead of being
        // deleted, so some contact remains. Once a triangle has blocked another, it is never deleted itself.
        boolean correctInsteadOfDeleteIfBlocked = !source.forceDeletionOnBlock || targetHasNoContacts;
        source.forceDeletionOnBlock = !correctInsteadOfDeleteIfBlocked;
        target.forceDeletionOnBlock = false;
    }

    /**
     * Port of MeshReduction.ReduceManifolds over the children {@code [start, start + count)} of the reduction, whose
     * triangles (mesh local space, scaled) are {@code triangles[start..start + count)}.
     *
     * @param requiresFlip true if the mesh is collidable B of the child manifolds (the triangle is child B)
     * @param queryMin     bounds of the query that found the triangles, in the mesh's local space
     */
    public void reduceManifolds(Triangle[] triangles, NonconvexReduction children, int start, int count, boolean requiresFlip,
                                       Vector3 queryMin, Vector3 queryMax, Matrix3x3 meshOrientation, Mesh mesh) {
        // Bepu skips huge sets (the large path's queries would get expensive).
        if (count > 1024)
            return;
        Matrix3x3.transpose(meshOrientation, meshInverseOrientation);
        final int bruteForceThreshold = 128;
        if (count < bruteForceThreshold) {
            // Few triangles: test every contact against every triangle of the pair.
            for (int i = 0; i < count; ++i)
                testTriangle(i, triangles[start + i], i);
            TestTriangle[] activeTriangles = testTriangles;
            for (int i = 0; i < count; ++i) {
                ConvexContactManifold sourceManifold = children.get(start + i).manifold;
                boolean faceFlagUnset = (sourceManifold.contacts[0].featureId & FACE_COLLISION_FLAG) == 0;
                if (faceFlagUnset && sourceManifold.count > 0) {
                    TestTriangle sourceTriangle = activeTriangles[i];
                    computeMeshSpaceContact(sourceManifold, meshInverseOrientation, requiresFlip, meshSpaceContact, meshSpaceNormal);
                    for (int j = 0; j < count; ++j) {
                        // (This includes the source triangle itself, which corrects interior contacts to the face normal.)
                        TestTriangle targetTriangle = activeTriangles[j];
                        if (shouldBlockNormal(targetTriangle, meshSpaceContact, meshSpaceNormal)) {
                            block(sourceTriangle, targetTriangle, children.get(start + targetTriangle.childIndex).manifold.count == 0);
                            break;
                        }
                    }
                } else if (!faceFlagUnset) {
                    // Face contacts can't be blocked; the flag has done its job.
                    clearFaceFlags(sourceManifold);
                }
            }
            for (int i = 0; i < count; ++i)
                tryApplyBlockToTriangle(activeTriangles[i], children, start, meshOrientation, requiresFlip);
        } else {
            // Many triangles: only test against the mesh triangles near each contact, found by small queries.
            slotsByMeshIndex.clear();
            int testTriangleCount = 0;
            for (int i = 0; i < count; ++i) {
                NonconvexReduction.Child child = children.get(start + i);
                if (child.manifold.count > 0) {
                    slotsByMeshIndex.put(requiresFlip ? child.childIndexB : child.childIndexA, testTriangleCount);
                    testTriangle(testTriangleCount++, triangles[start + i], i);
                }
            }
            float spanX = queryMax.x - queryMin.x, spanY = queryMax.y - queryMin.y, spanZ = queryMax.z - queryMin.z;
            float contactExpansion = Math.max(spanX, Math.max(spanY, spanZ)) * 1e-4f;
            int activeChildCount = testTriangleCount;
            for (int i = 0; i < activeChildCount; ++i) {
                TestTriangle sourceTriangle = testTriangles[i];
                ConvexContactManifold sourceManifold = children.get(start + sourceTriangle.childIndex).manifold;
                if ((sourceManifold.contacts[0].featureId & FACE_COLLISION_FLAG) == 0) {
                    computeMeshSpaceContact(sourceManifold, meshInverseOrientation, requiresFlip, meshSpaceContact, meshSpaceNormal);
                    contactQueryMin.set(meshSpaceContact).sub(scratch.set(contactExpansion));
                    contactQueryMax.set(meshSpaceContact).add(scratch.set(contactExpansion));
                    overlaps.clear();
                    mesh.findLocalOverlaps(contactQueryMin, contactQueryMax, null, overlaps);
                    for (int j = 0; j < overlaps.count; ++j) {
                        int triangleIndexInMesh = overlaps.get(j);
                        Integer slot = slotsByMeshIndex.get(triangleIndexInMesh);
                        if (slot == null) {
                            slot = testTriangleCount++;
                            slotsByMeshIndex.put(triangleIndexInMesh, slot);
                            // As in bepu, a newly loaded triangle's child index is its slot index.
                            testTriangle(slot, mesh.getLocalChild(triangleIndexInMesh, loaded), slot);
                        }
                        TestTriangle targetTriangle = testTriangles[slot];
                        if (shouldBlockNormal(targetTriangle, meshSpaceContact, meshSpaceNormal)) {
                            boolean targetHasNoContacts = targetTriangle.childIndex < activeChildCount
                                    && children.get(start + targetTriangle.childIndex).manifold.count == 0;
                            block(sourceTriangle, targetTriangle, targetHasNoContacts);
                            break;
                        }
                    }
                } else {
                    clearFaceFlags(sourceManifold);
                }
            }
            for (int i = 0; i < activeChildCount; ++i)
                tryApplyBlockToTriangle(testTriangles[i], children, start, meshOrientation, requiresFlip);
        }
    }
}
