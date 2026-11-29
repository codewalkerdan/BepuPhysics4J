package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.utilities.Vector3;

/**
 * Scalar port of ManifoldCandidateHelper: a small buffer of 2D contact candidates on a reference face, plus the
 * reduction to at most four contacts. Contact candidates live in the tangent space of face B.
 */
final class ManifoldCandidates {
    final int capacity;
    final float[] x;
    final float[] y;
    final float[] depth;
    final int[] featureId;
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
}
