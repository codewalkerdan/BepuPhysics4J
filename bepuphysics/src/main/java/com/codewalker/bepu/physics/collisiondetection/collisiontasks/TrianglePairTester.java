package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.MeshReduction;
import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of TrianglePairTester. Separating axis test in A's local space over the 9 edge-edge axes and both face
 * normals. Both triangles are one sided: contacts need the normal to leave B's front face and enter A's. Contacts come
 * from A's vertices inside B (face case) and B's edges clipped against A, all on the plane of the contact normal.
 */
public final class TrianglePairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new TrianglePairTester();
    }

    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Vector3 bA = new Vector3(), bB = new Vector3(), bC = new Vector3();
    private final Vector3 centerA = new Vector3(), centerB = new Vector3();
    private final Vector3 abA = new Vector3(), bcA = new Vector3(), caA = new Vector3();
    private final Vector3 abB = new Vector3(), bcB = new Vector3(), caB = new Vector3();
    private final Vector3 localNormal = new Vector3(), candidateNormal = new Vector3();
    private final Vector3 faceNormalA = new Vector3(), faceNormalB = new Vector3();
    private final Vector3 flattenX = new Vector3(), flattenY = new Vector3();
    private final Vector3 tangentBX = new Vector3(), tangentBY = new Vector3();
    private final Vector3 s0 = new Vector3(), s1 = new Vector3();
    private final ManifoldCandidates candidates = new ManifoldCandidates(6);
    private float depth;
    // Flattened (onto the contact plane) vertices; index 0..2 = A's a, b, c, 3..5 = B's.
    private final float[] fx = new float[6], fy = new float[6];

    private static float depthForNormal(Vector3 aA, Vector3 bA, Vector3 cA, Vector3 aB, Vector3 bB, Vector3 cB, Vector3 normal) {
        float dA = Vector3.dot(normal, aA), dB = Vector3.dot(normal, bA), dC = Vector3.dot(normal, cA);
        float minA = Math.min(dA, Math.min(dB, dC)), maxA = Math.max(dA, Math.max(dB, dC));
        dA = Vector3.dot(normal, aB);
        dB = Vector3.dot(normal, bB);
        dC = Vector3.dot(normal, cB);
        float minB = Math.min(dA, Math.min(dB, dC)), maxB = Math.max(dA, Math.max(dB, dC));
        return Math.min(maxA - minB, maxB - minA);
    }

    private void testEdgeEdge(Triangle a, Vector3 edgeDirectionA, Vector3 edgeDirectionB, boolean first) {
        candidateNormal.cross(edgeDirectionA, edgeDirectionB);
        float normalLength = candidateNormal.length();
        candidateNormal.scale(1f / normalLength);
        float candidateDepth = depthForNormal(a.a, a.b, a.c, bA, bB, bC, candidateNormal);
        if (normalLength < 1e-10f)
            candidateDepth = Float.MAX_VALUE;
        if (first) {
            depth = candidateDepth;
            localNormal.set(candidateNormal);
        } else {
            select(candidateDepth, candidateNormal);
        }
    }

    private void select(float depthCandidate, Vector3 normalCandidate) {
        if (depthCandidate < depth)
            localNormal.set(normalCandidate);
        depth = Math.min(depth, depthCandidate);
    }

    /** Port of TryAddTriangleAVertex: adds A's vertex if its projection along the normal lies strictly inside B. */
    private void tryAddTriangleAVertex(Vector3 vertex, int index, float inverseContactNormalDotFaceNormalB, float minimumDepth) {
        float vx = fx[index], vy = fy[index];
        float edgeABX = fx[4] - fx[3], edgeABY = fy[4] - fy[3];
        float edgeBCX = fx[5] - fx[4], edgeBCY = fy[5] - fy[4];
        float edgeCAX = fx[3] - fx[5], edgeCAY = fy[3] - fy[5];
        float bAToVertexX = vx - fx[3], bAToVertexY = vy - fy[3];
        float bBToVertexX = vx - fx[4], bBToVertexY = vy - fy[4];
        float abEdgePlaneDot = bAToVertexY * edgeABX - bAToVertexX * edgeABY;
        float bcEdgePlaneDot = bBToVertexY * edgeBCX - bBToVertexX * edgeBCY;
        float caEdgePlaneDot = bAToVertexY * edgeCAX - bAToVertexX * edgeCAY;
        boolean contained = abEdgePlaneDot > 0 && bcEdgePlaneDot > 0 && caEdgePlaneDot > 0;
        float distance = Vector3.dot(s0.sub(centerB, vertex), faceNormalB);
        float candidateDepth = distance * inverseContactNormalDotFaceNormalB;
        Vector3 offsetOnB = s1.set(vertex).addScaled(localNormal, candidateDepth).sub(centerB);
        if (candidateDepth >= minimumDepth && contained)
            candidates.addWithDepth(Vector3.dot(offsetOnB, tangentBX), Vector3.dot(offsetOnB, tangentBY), candidateDepth, index);
    }

    private boolean clipIntersectionExists;
    private float clipTB, clipDepthContributionA;

    /** Port of ClipEdge (flattened B edge against one flattened A edge). */
    private void clipEdge(float edgeStartBX, float edgeStartBY, float edgeOffsetBX, float edgeOffsetBY,
                          float edgeStartAX, float edgeStartAY, float edgeOffsetAX, float edgeOffsetAY, float inverseEdgeLengthSquaredA,
                          float edgeStartADotNormal, float edgeOffsetADotNormal) {
        float edgePlaneNormalDot = (edgeStartAX - edgeStartBX) * edgeOffsetAY - (edgeStartAY - edgeStartBY) * edgeOffsetAX;
        float velocity = edgeOffsetBX * edgeOffsetAY - edgeOffsetBY * edgeOffsetAX;
        final float parallelThreshold = 1e-20f;
        float denominator = Math.abs(velocity) < parallelThreshold ? (velocity < 0 ? -parallelThreshold : parallelThreshold) : velocity;
        clipTB = edgePlaneNormalDot / denominator;
        float intersectionPointX = clipTB * edgeOffsetBX + edgeStartBX;
        float intersectionPointY = clipTB * edgeOffsetBY + edgeStartBY;
        float tA = ((intersectionPointX - edgeStartAX) * edgeOffsetAX + (intersectionPointY - edgeStartAY) * edgeOffsetAY) * inverseEdgeLengthSquaredA;
        clipIntersectionExists = tA >= 0 && tA <= 1;
        clipDepthContributionA = edgeStartADotNormal + edgeOffsetADotNormal * tA;
    }

    /** Port of ClipBEdgeAgainstABounds. {@code startB} indexes the flattened B edge start (3..5). */
    private void clipBEdgeAgainstABounds(int startB, int endB, Vector3 edgeStartB, Vector3 edgeOffsetB, int entryId, int exitIdOffset,
                                         float[] inverseEdgeLengthSquaredA, float[] vertexDotNormalA, float[] edgeDotNormalA, float minimumDepth) {
        float flatStartX = fx[startB], flatStartY = fy[startB];
        float flatOffsetX = fx[endB] - flatStartX, flatOffsetY = fy[endB] - flatStartY;
        float tAB = 0, tBC = 0, tCA = 0, depthAB = 0, depthBC = 0, depthCA = 0;
        boolean abIntersected = false, bcIntersected = false, caIntersected = false;
        for (int edge = 0; edge < 3; ++edge) {
            int start = edge, end = edge == 2 ? 0 : edge + 1;
            clipEdge(flatStartX, flatStartY, flatOffsetX, flatOffsetY, fx[start], fy[start], fx[end] - fx[start], fy[end] - fy[start],
                    inverseEdgeLengthSquaredA[edge], vertexDotNormalA[edge], edgeDotNormalA[edge]);
            switch (edge) {
                case 0 -> {
                    abIntersected = clipIntersectionExists;
                    tAB = clipTB;
                    depthAB = clipDepthContributionA;
                }
                case 1 -> {
                    bcIntersected = clipIntersectionExists;
                    tBC = clipTB;
                    depthBC = clipDepthContributionA;
                }
                default -> {
                    caIntersected = clipIntersectionExists;
                    tCA = clipTB;
                    depthCA = clipDepthContributionA;
                }
            }
        }
        final float minValue = -Float.MAX_VALUE, maxValue = Float.MAX_VALUE;
        float entry = Math.min(abIntersected ? tAB : maxValue, Math.min(bcIntersected ? tBC : maxValue, caIntersected ? tCA : maxValue));
        float exit = Math.max(abIntersected ? tAB : minValue, Math.max(bcIntersected ? tBC : minValue, caIntersected ? tCA : minValue));
        float depthContributionAAtEntry = entry == tAB ? depthAB : entry == tBC ? depthBC : depthCA;
        float depthContributionAAtExit = exit == tAB ? depthAB : exit == tBC ? depthBC : depthCA;
        // No intersections at all: no contacts from this edge.
        if (entry == minValue || exit == maxValue)
            return;
        entry = Math.max(0, entry);
        exit = Math.min(1, exit);
        float edgeStartBDotNormal = Vector3.dot(edgeStartB, localNormal);
        float edgeOffsetBDotNormal = Vector3.dot(edgeOffsetB, localNormal);
        float depthContributionBAtEntry = edgeStartBDotNormal + entry * edgeOffsetBDotNormal;
        float depthContributionBAtExit = edgeStartBDotNormal + exit * edgeOffsetBDotNormal;
        Vector3 offset = s0.sub(edgeStartB, centerB);
        float offsetX = Vector3.dot(offset, tangentBX), offsetY = Vector3.dot(offset, tangentBY);
        float edgeDirectionX = Vector3.dot(tangentBX, edgeOffsetB), edgeDirectionY = Vector3.dot(tangentBY, edgeOffsetB);
        float entryDepth = depthContributionBAtEntry - depthContributionAAtEntry;
        if (entryDepth >= minimumDepth && candidates.count < 6 && exit - entry >= 1e-5f && entry < 1 && entry > 0)
            candidates.addWithDepth(entry * edgeDirectionX + offsetX, entry * edgeDirectionY + offsetY, entryDepth, entryId);
        float exitDepth = depthContributionBAtExit - depthContributionAAtExit;
        if (exitDepth >= minimumDepth && candidates.count < 6 && exit >= entry && exit <= 1 && exit >= 0)
            candidates.addWithDepth(exit * edgeDirectionX + offsetX, exit * edgeDirectionY + offsetY, exitDepth, entryId + exitIdOffset);
    }

    private final float[] inverseEdgeLengthSquaredA = new float[3], vertexDotNormalA = new float[3], edgeDotNormalA = new float[3];

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Triangle a = (Triangle) shapeA;
        Triangle b = (Triangle) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRB, worldRA, rB);
        Matrix3x3.transformTranspose(offsetB, worldRA, localOffsetB);
        Matrix3x3.transform(b.a, rB, bA).add(localOffsetB);
        Matrix3x3.transform(b.b, rB, bB).add(localOffsetB);
        Matrix3x3.transform(b.c, rB, bC).add(localOffsetB);
        centerB.set(bA).add(bB).add(bC).scale(1f / 3f);
        abB.sub(bB, bA);
        bcB.sub(bC, bB);
        caB.sub(bA, bC);
        centerA.set(a.a).add(a.b).add(a.c).scale(1f / 3f);
        abA.sub(a.b, a.a);
        bcA.sub(a.c, a.b);
        caA.sub(a.a, a.c);

        testEdgeEdge(a, abA, abB, true);
        testEdgeEdge(a, abA, bcB, false);
        testEdgeEdge(a, abA, caB, false);
        testEdgeEdge(a, bcA, abB, false);
        testEdgeEdge(a, bcA, bcB, false);
        testEdgeEdge(a, bcA, caB, false);
        testEdgeEdge(a, caA, abB, false);
        testEdgeEdge(a, caA, bcB, false);
        testEdgeEdge(a, caA, caB, false);

        faceNormalA.cross(abA, caA);
        float faceNormalALength = faceNormalA.length();
        faceNormalA.scale(1f / faceNormalALength);
        select(depthForNormal(a.a, a.b, a.c, bA, bB, bC, faceNormalA), faceNormalA);
        faceNormalB.cross(abB, caB);
        float faceNormalBLength = faceNormalB.length();
        faceNormalB.scale(1f / faceNormalBLength);
        select(depthForNormal(a.a, a.b, a.c, bA, bB, bC, faceNormalB), faceNormalB);

        float abALengthSquared = abA.lengthSquared(), abBLengthSquared = abB.lengthSquared();
        float caALengthSquared = caA.lengthSquared(), caBLengthSquared = caB.lengthSquared();
        // Calibrate the normal to point from B to A.
        if (Vector3.dot(localNormal, s0.sub(centerB, centerA)) > 0)
            localNormal.negate();
        float minimumDepth = -speculativeMargin;
        float localNormalDotFaceNormalA = Vector3.dot(localNormal, faceNormalA);
        float localNormalDotFaceNormalB = Vector3.dot(localNormal, faceNormalB);
        float epsilonScaleA = Triangle.computeEpsilonScale(abALengthSquared, caALengthSquared);
        float epsilonScaleB = Triangle.computeEpsilonScale(abBLengthSquared, caBLengthSquared);
        boolean allowContacts = Triangle.isNondegenerate(abALengthSquared, caALengthSquared, faceNormalALength)
                && Triangle.isNondegenerate(abBLengthSquared, caBLengthSquared, faceNormalBLength)
                && depth >= minimumDepth
                && localNormalDotFaceNormalA < -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD
                && localNormalDotFaceNormalB > Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD;
        if (!allowContacts)
            return;

        // Flatten both triangles onto the contact plane.
        Helpers.buildOrthonormalBasis(localNormal, flattenX, flattenY);
        flatten(0, a.a);
        flatten(1, a.b);
        flatten(2, a.c);
        flatten(3, bA);
        flatten(4, bB);
        flatten(5, bC);
        boolean useFaceCaseForB = !(Math.abs(localNormalDotFaceNormalB) < 0.2f);
        tangentBX.set(abB).scale((float) (1 / Math.sqrt(abBLengthSquared)));
        tangentBY.cross(tangentBX, faceNormalB);

        candidates.clear();
        if (useFaceCaseForB) {
            float inverseContactNormalDotFaceNormalB = 1f / localNormalDotFaceNormalB;
            tryAddTriangleAVertex(a.a, 0, inverseContactNormalDotFaceNormalB, minimumDepth);
            tryAddTriangleAVertex(a.b, 1, inverseContactNormalDotFaceNormalB, minimumDepth);
            tryAddTriangleAVertex(a.c, 2, inverseContactNormalDotFaceNormalB, minimumDepth);
        }
        if (candidates.count < 3) {
            for (int i = 0; i < 3; ++i) {
                int next = i == 2 ? 0 : i + 1;
                float ex = fx[next] - fx[i], ey = fy[next] - fy[i];
                inverseEdgeLengthSquaredA[i] = 1f / (ex * ex + ey * ey);
            }
            vertexDotNormalA[0] = Vector3.dot(localNormal, a.a);
            vertexDotNormalA[1] = Vector3.dot(localNormal, a.b);
            vertexDotNormalA[2] = Vector3.dot(localNormal, a.c);
            edgeDotNormalA[0] = Vector3.dot(localNormal, abA);
            edgeDotNormalA[1] = Vector3.dot(localNormal, bcA);
            edgeDotNormalA[2] = Vector3.dot(localNormal, caA);
            clipBEdgeAgainstABounds(3, 4, bA, abB, 3, 3, inverseEdgeLengthSquaredA, vertexDotNormalA, edgeDotNormalA, minimumDepth);
            clipBEdgeAgainstABounds(4, 5, bB, bcB, 4, 3, inverseEdgeLengthSquaredA, vertexDotNormalA, edgeDotNormalA, minimumDepth);
            clipBEdgeAgainstABounds(5, 3, bC, caB, 5, 3, inverseEdgeLengthSquaredA, vertexDotNormalA, edgeDotNormalA, minimumDepth);
        }
        candidates.reduce(Math.min(epsilonScaleA, epsilonScaleB), minimumDepth);

        Matrix3x3.transform(localNormal, worldRA, manifold.normal);
        int faceFlag = localNormalDotFaceNormalB >= MeshReduction.MINIMUM_DOT_FOR_FACE_COLLISION ? MeshReduction.FACE_COLLISION_FLAG : 0;
        for (int i = 0; i < 4; ++i) {
            int c = candidates.reduced[i];
            if (c < 0)
                continue;
            s0.set(centerB).addScaled(tangentBX, candidates.x[c]).addScaled(tangentBY, candidates.y[c]);
            Matrix3x3.transform(s0, worldRA, s1);
            manifold.add(s1, candidates.depth[c], candidates.featureId[c] + (i == 0 ? faceFlag : 0));
        }
    }

    private void flatten(int index, Vector3 v) {
        fx[index] = Vector3.dot(v, flattenX);
        fy[index] = Vector3.dot(v, flattenY);
    }
}
