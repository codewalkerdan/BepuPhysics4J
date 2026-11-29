package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Scalar port of ManifoldCandidateHelper: a small buffer of 2D contact candidates on a reference face, plus the
 * reduction to at most four contacts. Contact candidates live in the tangent space of face B.
 */
final class ManifoldCandidates {
    int capacity;
    float[] x;
    float[] y;
    float[] depth;
    int[] featureId;
    int count;

    // Reduction output: indices into the candidate arrays, or -1.
    final int[] reduced = new int[4];

    ManifoldCandidates(int capacity) {
        this.capacity = capacity;
        x = new float[capacity];
        y = new float[capacity];
        depth = new float[capacity];
        featureId = new int[capacity];
    }

    /** Grows the buffers (discarding contents) so that at least {@code required} candidates fit. */
    void ensureCapacity(int required) {
        if (required <= capacity)
            return;
        capacity = Math.max(required, capacity * 2);
        x = new float[capacity];
        y = new float[capacity];
        depth = new float[capacity];
        featureId = new int[capacity];
        count = 0;
    }

    void clear() {
        count = 0;
    }

    void add(float cx, float cy, int id) {
        x[count] = cx;
        y[count] = cy;
        featureId[count] = id;
        ++count;
    }

    void addWithDepth(float cx, float cy, float d, int id) {
        x[count] = cx;
        y[count] = cy;
        depth[count] = d;
        featureId[count] = id;
        ++count;
    }

    /** Port of ComputeDepthsForReduction (scalar). */
    void computeDepths(Vector3 faceNormalA, float inverseFaceNormalADotNormal, Vector3 faceCenterBToFaceCenterA, Vector3 tangentBX, Vector3 tangentBY) {
        float ax = faceNormalA.x * inverseFaceNormalADotNormal, ay = faceNormalA.y * inverseFaceNormalADotNormal, az = faceNormalA.z * inverseFaceNormalADotNormal;
        float negativeBaseDot = faceCenterBToFaceCenterA.x * ax + faceCenterBToFaceCenterA.y * ay + faceCenterBToFaceCenterA.z * az;
        float xDot = tangentBX.x * ax + tangentBX.y * ay + tangentBX.z * az;
        float yDot = tangentBY.x * ax + tangentBY.y * ay + tangentBY.z * az;
        for (int i = 0; i < count; ++i)
            depth[i] = x[i] * xDot + y[i] * yDot - negativeBaseDot;
    }

    /**
     * Port of InternalReduce: picks up to four representative candidates (deepest/extreme, most distant, then min and
     * max signed area). Results in {@link #reduced}; entries are -1 when the slot does not exist.
     */
    void reduce(float epsilonScale, float minimumDepth) {
        reduced[0] = reduced[1] = reduced[2] = reduced[3] = -1;
        if (count == 0)
            return;
        float bestScore = -Float.MAX_VALUE;
        float extremityScale = epsilonScale * 1e-2f;
        int c0 = -1;
        for (int i = 0; i < count; ++i) {
            if (!(depth[i] > minimumDepth))
                continue;
            float extremity = Math.abs(x[i] * 0.7946897654f + y[i] * 0.60701579614f);
            float candidateScore = depth[i] + (depth[i] >= 0 ? extremity * extremityScale : 0);
            if (candidateScore > bestScore) {
                bestScore = candidateScore;
                c0 = i;
            }
        }
        if (c0 < 0)
            return;
        reduced[0] = c0;
        float maxDistanceSquared = 0;
        int c1 = -1;
        for (int i = 0; i < count; ++i) {
            if (!(depth[i] > minimumDepth))
                continue;
            float ox = x[i] - x[c0], oy = y[i] - y[c0];
            float distanceSquared = ox * ox + oy * oy;
            if (distanceSquared > maxDistanceSquared) {
                maxDistanceSquared = distanceSquared;
                c1 = i;
            }
        }
        if (c1 >= 0 && maxDistanceSquared > epsilonScale * epsilonScale * 1e-6f)
            reduced[1] = c1;
        // Note: as in bepu, the area search uses contact1 even when it was rejected by the epsilon (it is then near contact0).
        float edgeOffsetX = c1 >= 0 ? x[c1] - x[c0] : 0;
        float edgeOffsetY = c1 >= 0 ? y[c1] - y[c0] : 0;
        float minSignedArea = 0, maxSignedArea = 0;
        int c2 = -1, c3 = -1;
        for (int i = 0; i < count; ++i) {
            if (!(depth[i] > minimumDepth))
                continue;
            float ox = x[i] - x[c0], oy = y[i] - y[c0];
            float signedArea = ox * edgeOffsetY - oy * edgeOffsetX;
            if (depth[i] < 0)
                signedArea *= 0.25f;
            if (signedArea < minSignedArea) {
                minSignedArea = signedArea;
                c2 = i;
            }
            if (signedArea > maxSignedArea) {
                maxSignedArea = signedArea;
                c3 = i;
            }
        }
        float epsilon = maxDistanceSquared * maxDistanceSquared * 1e-6f;
        if (c2 >= 0 && minSignedArea * minSignedArea > epsilon)
            reduced[2] = c2;
        if (c3 >= 0 && maxSignedArea * maxSignedArea > epsilon)
            reduced[3] = c3;
    }

    private void removeAt(int index) {
        int last = count - 1;
        if (index < last) {
            x[index] = x[last];
            y[index] = y[last];
            depth[index] = depth[last];
            featureId[index] = featureId[last];
        }
        --count;
    }

    private final Vector3 placeScratch = new Vector3();

    private void place(int index, Vector3 faceCenterB, Vector3 tangentBX, Vector3 tangentBY, Matrix3x3 rotationToWorld, Vector3 worldOffsetB, ConvexContactManifold manifold) {
        placeScratch.set(faceCenterB).addScaled(tangentBX, x[index]).addScaled(tangentBY, y[index]);
        Matrix3x3.transform(placeScratch, rotationToWorld, placeScratch);
        placeScratch.add(worldOffsetB);
        manifold.add(placeScratch, depth[index], featureId[index]);
    }

    /**
     * Port of the scalar ManifoldCandidateHelper.Reduce used by the hull testers: computes depths along the normal
     * against face A, drops candidates below the minimum depth, keeps at most four representatives and adds them to
     * the manifold (positions in world orientation, relative to A). Candidates are in face B's tangent space.
     * Consumes the candidate list.
     */
    void reduceInto(Vector3 faceNormalA, float inverseFaceNormalADotLocalNormal, Vector3 faceCenterA, Vector3 faceCenterB, Vector3 tangentBX, Vector3 tangentBY,
                    float epsilonScale, float minimumDepth, Matrix3x3 rotationToWorld, Vector3 worldOffsetB, ConvexContactManifold manifold) {
        if (count == 0)
            return;
        float ax = faceNormalA.x * inverseFaceNormalADotLocalNormal, ay = faceNormalA.y * inverseFaceNormalADotLocalNormal, az = faceNormalA.z * inverseFaceNormalADotLocalNormal;
        float baseDot = (faceCenterB.x - faceCenterA.x) * ax + (faceCenterB.y - faceCenterA.y) * ay + (faceCenterB.z - faceCenterA.z) * az;
        float xDot = tangentBX.x * ax + tangentBX.y * ay + tangentBX.z * az;
        float yDot = tangentBY.x * ax + tangentBY.y * ay + tangentBY.z * az;
        for (int i = count - 1; i >= 0; --i) {
            depth[i] = baseDot + x[i] * xDot + y[i] * yDot;
            if (depth[i] < minimumDepth)
                removeAt(i);
        }
        if (count <= 4) {
            for (int i = 0; i < count; ++i)
                place(i, faceCenterB, tangentBX, tangentBY, rotationToWorld, worldOffsetB, manifold);
            return;
        }
        // Deepest (with a slight bias toward extreme points so the choice is stable).
        float bestScore0 = -Float.MAX_VALUE;
        int bestIndex0 = 0;
        float extremityScale = epsilonScale * 1e-2f;
        float extremityX = 0.7946897654f * extremityScale, extremityY = 0.60701579614f * extremityScale;
        for (int i = 0; i < count; ++i) {
            float score = depth[i];
            if (depth[i] >= 0)
                score += Math.abs(x[i] * extremityX + y[i] * extremityY);
            if (score > bestScore0) {
                bestScore0 = score;
                bestIndex0 = i;
            }
        }
        float x0 = x[bestIndex0], y0 = y[bestIndex0];
        place(bestIndex0, faceCenterB, tangentBX, tangentBY, rotationToWorld, worldOffsetB, manifold);
        removeAt(bestIndex0);
        // Most distant from the first.
        float maximumDistanceSquared = -1;
        int bestIndex1 = 0;
        for (int i = 0; i < count; ++i) {
            float ox = x[i] - x0, oy = y[i] - y0;
            float distanceSquared = ox * ox + oy * oy;
            if (distanceSquared > maximumDistanceSquared) {
                maximumDistanceSquared = distanceSquared;
                bestIndex1 = i;
            }
        }
        if (maximumDistanceSquared < 1e-6f * epsilonScale * epsilonScale)
            return;
        float x1 = x[bestIndex1], y1 = y[bestIndex1];
        place(bestIndex1, faceCenterB, tangentBX, tangentBY, rotationToWorld, worldOffsetB, manifold);
        removeAt(bestIndex1);
        // Largest triangles on either side of the first edge.
        float edgeOffsetX = x1 - x0, edgeOffsetY = y1 - y0;
        float minSignedArea = 0, maxSignedArea = 0;
        int bestIndex2 = 0, bestIndex3 = 0;
        for (int i = 0; i < count; ++i) {
            float signedArea = (x[i] - x0) * edgeOffsetY - (y[i] - y0) * edgeOffsetX;
            if (depth[i] < 0)
                signedArea *= 0.25f;
            if (signedArea < minSignedArea) {
                minSignedArea = signedArea;
                bestIndex2 = i;
            }
            if (signedArea > maxSignedArea) {
                maxSignedArea = signedArea;
                bestIndex3 = i;
            }
        }
        float areaEpsilon = maximumDistanceSquared * maximumDistanceSquared * 1e-6f;
        if (minSignedArea * minSignedArea > areaEpsilon)
            place(bestIndex2, faceCenterB, tangentBX, tangentBY, rotationToWorld, worldOffsetB, manifold);
        if (maxSignedArea * maxSignedArea > areaEpsilon)
            place(bestIndex3, faceCenterB, tangentBX, tangentBY, rotationToWorld, worldOffsetB, manifold);
    }
}
