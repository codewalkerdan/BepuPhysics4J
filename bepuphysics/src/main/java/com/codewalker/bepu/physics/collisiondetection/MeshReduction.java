package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;
import java.util.HashMap;

/**
 * Mesh boundary smoothing: removes or corrects triangle contacts whose normals would push a shape into a neighboring
 * triangle (e.g. catching on the internal edges of a flat floor). Port of BepuPhysics.CollisionDetection.MeshReduction
 * (the static ReduceManifolds and its helpers; the continuation itself is replaced by {@link CompoundCollisions}).
 */
public final class MeshReduction {
    /** Added to a triangle contact's feature id when the contact normal is the triangle's face normal. */
    public static final int FACE_COLLISION_FLAG = 32768;
    /** Minimum dot product between the contact normal and the face normal for a contact to count as a face collision. */
    public static final float MINIMUM_DOT_FOR_FACE_COLLISION = 0.999999f;

    private MeshReduction() {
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

        TestTriangle(Triangle triangle, int sourceChildIndex) {
            Vector3 a = triangle.a, b = triangle.b, c = triangle.c;
            Vector3 ab = new Vector3().sub(b, a);
            Vector3 bc = new Vector3().sub(c, b);
            Vector3 ca = new Vector3().sub(a, c);
            // The threshold scales with the triangle's size (and a little with its distance from the origin, for precision).
            distanceThreshold = 1e-3f * (float) Math.sqrt(Math.max(a.lengthSquared() * 1e-4f, Math.max(ab.lengthSquared(), ca.lengthSquared())));
            Vector3 n = new Vector3().cross(ab, ca);
            Vector3[] normals = {n, new Vector3().cross(n, ab), new Vector3().cross(n, bc), new Vector3().cross(n, ca)};
            Vector3[] anchors = {a, a, b, c};
            for (int k = 0; k < 4; ++k) {
                float inverseLength = 1f / normals[k].length();
                nx[k] = normals[k].x * inverseLength;
                ny[k] = normals[k].y * inverseLength;
                nz[k] = normals[k].z * inverseLength;
                anchorX[k] = anchors[k].x;
                anchorY[k] = anchors[k].y;
                anchorZ[k] = anchors[k].z;
            }
            childIndex = sourceChildIndex;
            blocked = false;
            forceDeletionOnBlock = true;
        }
    }

    /** Port of MeshReduction.ComputeMeshSpaceContact: the deepest contact and the normal pointing into the mesh, in mesh space. */
    private static void computeMeshSpaceContact(ConvexContactManifold manifold, Matrix3x3 inverseMeshOrientation, boolean requiresFlip,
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
            Matrix3x3.transform(new Vector3().sub(offset, manifold.offsetB), inverseMeshOrientation, meshSpaceContact);
            Matrix3x3.transform(new Vector3(manifold.normal).negate(), inverseMeshOrientation, meshSpaceNormal);
        } else {
            Matrix3x3.transform(offset, inverseMeshOrientation, meshSpaceContact);
            Matrix3x3.transform(manifold.normal, inverseMeshOrientation, meshSpaceNormal);
        }
    }

    /** Port of MeshReduction.ShouldBlockNormal: whether the triangle forbids a contact at the point with the given normal. */
    private static boolean shouldBlockNormal(TestTriangle triangle, Vector3 meshSpaceContact, Vector3 meshSpaceNormal) {
        float[] distance = new float[4];
        for (int k = 0; k < 4; ++k) {
            distance[k] = (meshSpaceContact.x - triangle.anchorX[k]) * triangle.nx[k] + (meshSpaceContact.y - triangle.anchorY[k]) * triangle.ny[k]
                    + (meshSpaceContact.z - triangle.anchorZ[k]) * triangle.nz[k];
        }
        // The contact must be on the triangle (within the threshold) to be blocked by it.
        if (Math.abs(distance[0]) <= triangle.distanceThreshold && distance[1] <= triangle.distanceThreshold
                && distance[2] <= triangle.distanceThreshold && distance[3] <= triangle.distanceThreshold) {
            float negativeThreshold = triangle.distanceThreshold * -1e-2f;
            boolean onAB = distance[1] >= negativeThreshold;
            boolean onBC = distance[2] >= negativeThreshold;
            boolean onCA = distance[3] >= negativeThreshold;
            float[] normalDot = new float[4];
            for (int k = 0; k < 4; ++k)
                normalDot[k] = triangle.nx[k] * meshSpaceNormal.x + triangle.ny[k] * meshSpaceNormal.y + triangle.nz[k] * meshSpaceNormal.z;
            // A normal on the back side of the triangle can't be blocked by it.
            if (normalDot[0] > -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD)
                return false;
            if (!onAB && !onBC && !onCA) {
                // In the interior: any normal other than the face normal is blocked.
                return true;
            } else {
                // On an edge (or vertex): blocked only if the normal leans outward past an edge it is on, and not inward
                // past any of them.
                final float infringementEpsilon = 1e-6f;
                if ((onAB && normalDot[1] > infringementEpsilon) || (onBC && normalDot[2] > infringementEpsilon) || (onCA && normalDot[3] > infringementEpsilon)) {
                    final float secondaryInfringementEpsilon = -1e-2f;
                    if ((!onAB || normalDot[1] > secondaryInfringementEpsilon) && (!onBC || normalDot[2] > secondaryInfringementEpsilon)
                            && (!onCA || normalDot[3] > secondaryInfringementEpsilon)) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    /** Port of MeshReduction.TryApplyBlockToTriangle. */
    private static void tryApplyBlockToTriangle(TestTriangle triangle, NonconvexReduction children, int start, Matrix3x3 meshOrientation, boolean requiresFlip) {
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
                Vector3 corrected = requiresFlip ? new Vector3(triangle.correctedNormal) : new Vector3(triangle.correctedNormal).negate();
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
    public static void reduceManifolds(Triangle[] triangles, NonconvexReduction children, int start, int count, boolean requiresFlip,
                                       Vector3 queryMin, Vector3 queryMax, Matrix3x3 meshOrientation, Mesh mesh) {
        // Bepu skips huge sets (the large path's queries would get expensive).
        if (count > 1024)
            return;
        Matrix3x3 meshInverseOrientation = Matrix3x3.transpose(meshOrientation, new Matrix3x3());
        Vector3 meshSpaceContact = new Vector3(), meshSpaceNormal = new Vector3();
        final int bruteForceThreshold = 128;
        if (count < bruteForceThreshold) {
            // Few triangles: test every contact against every triangle of the pair.
            TestTriangle[] activeTriangles = new TestTriangle[count];
            for (int i = 0; i < count; ++i)
                activeTriangles[i] = new TestTriangle(triangles[start + i], i);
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
            HashMap<Integer, Integer> slotsByMeshIndex = new HashMap<>(count * 2);
            ArrayList<TestTriangle> testTriangles = new ArrayList<>(count * 2);
            for (int i = 0; i < count; ++i) {
                NonconvexReduction.Child child = children.get(start + i);
                if (child.manifold.count > 0) {
                    slotsByMeshIndex.put(requiresFlip ? child.childIndexB : child.childIndexA, testTriangles.size());
                    testTriangles.add(new TestTriangle(triangles[start + i], i));
                }
            }
            float spanX = queryMax.x - queryMin.x, spanY = queryMax.y - queryMin.y, spanZ = queryMax.z - queryMin.z;
            float contactExpansion = Math.max(spanX, Math.max(spanY, spanZ)) * 1e-4f;
            int activeChildCount = testTriangles.size();
            IntList overlaps = new IntList(16);
            Triangle loaded = new Triangle();
            Vector3 contactQueryMin = new Vector3(), contactQueryMax = new Vector3();
            for (int i = 0; i < activeChildCount; ++i) {
                TestTriangle sourceTriangle = testTriangles.get(i);
                ConvexContactManifold sourceManifold = children.get(start + sourceTriangle.childIndex).manifold;
                if ((sourceManifold.contacts[0].featureId & FACE_COLLISION_FLAG) == 0) {
                    computeMeshSpaceContact(sourceManifold, meshInverseOrientation, requiresFlip, meshSpaceContact, meshSpaceNormal);
                    contactQueryMin.set(meshSpaceContact).sub(new Vector3(contactExpansion));
                    contactQueryMax.set(meshSpaceContact).add(new Vector3(contactExpansion));
                    overlaps.clear();
                    mesh.findLocalOverlaps(contactQueryMin, contactQueryMax, null, overlaps);
                    for (int j = 0; j < overlaps.count; ++j) {
                        int triangleIndexInMesh = overlaps.get(j);
                        Integer slot = slotsByMeshIndex.get(triangleIndexInMesh);
                        if (slot == null) {
                            slot = testTriangles.size();
                            slotsByMeshIndex.put(triangleIndexInMesh, slot);
                            // As in bepu, a newly loaded triangle's child index is its slot index.
                            testTriangles.add(new TestTriangle(mesh.getLocalChild(triangleIndexInMesh, loaded), slot));
                        }
                        TestTriangle targetTriangle = testTriangles.get(slot);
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
                tryApplyBlockToTriangle(testTriangles.get(i), children, start, meshOrientation, requiresFlip);
        }
    }
}
