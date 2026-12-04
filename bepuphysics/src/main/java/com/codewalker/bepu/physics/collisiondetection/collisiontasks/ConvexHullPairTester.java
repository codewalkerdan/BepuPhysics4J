package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.physics.constraints.Helpers;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of ConvexHullPairTester: representative faces are picked on both hulls, B's face edges are clipped against A's
 * face edge planes, A's face vertices inside B's face are added, and the candidates are reduced.
 */
public final class ConvexHullPairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new ConvexHullPairTester();
    }

    private final DepthRefiner<ConvexHull, ConvexHull> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.CONVEX_HULL);
    private final ConvexHullTestHelper setup = new ConvexHullTestHelper();
    private final ManifoldCandidates candidates = new ManifoldCandidates(16);
    private final Vector3 localNormal = new Vector3(), closestOnB = new Vector3(), localNormalInA = new Vector3(), closestOnAInA = new Vector3();
    private final Vector3 faceNormalA = new Vector3(), bFaceX = new Vector3(), bFaceY = new Vector3(), previousVertexA = new Vector3();
    private final Vector3 edgeOffsetB = new Vector3(), edgePlaneNormalB = new Vector3(), toEdgeA = new Vector3(), point = new Vector3(), scratch = new Vector3();
    // Cached A face edges (in B's local space).
    private Vector3[] cachedVertex = new Vector3[0], cachedEdgePlaneNormal = new Vector3[0];
    private float[] cachedMaximumContainmentDot = new float[0];

    private void ensureCache(int count) {
        if (cachedVertex.length >= count)
            return;
        int capacity = Math.max(count, cachedVertex.length * 2);
        cachedVertex = new Vector3[capacity];
        cachedEdgePlaneNormal = new Vector3[capacity];
        cachedMaximumContainmentDot = new float[capacity];
        for (int i = 0; i < capacity; ++i) {
            cachedVertex[i] = new Vector3();
            cachedEdgePlaneNormal[i] = new Vector3();
        }
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        ConvexHull a = (ConvexHull) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        setup.setup(offsetB, orientationA, orientationB);
        Matrix3x3 rA = setup.rA;
        Vector3 localOffsetA = setup.localOffsetA;
        float epsilonScale = Math.min(a.estimateEpsilonScale(), b.estimateEpsilonScale());
        float depthThreshold = -speculativeMargin;
        refiner.findMinimumDepth(b, a, localOffsetA, rA, setup.initialNormal, 1e-5f * epsilonScale, depthThreshold, 25);
        float depth = refiner.depth;
        localNormal.set(refiner.normal);
        closestOnB.set(refiner.witnessOnA);
        Matrix3x3.transform(localNormal, setup.worldRB, manifold.normal);
        if (depth < depthThreshold)
            return;

        // Representative face on A (picked in A's local space, against the negated normal).
        Matrix3x3.transformTranspose(localNormal, rA, localNormalInA).negate();
        scratch.set(closestOnB).addScaled(localNormal, -depth).sub(localOffsetA);
        Matrix3x3.transformTranspose(scratch, rA, closestOnAInA);
        float boundingPlaneEpsilon = 1e-3f * epsilonScale;
        int faceIndexA = ConvexHullTestHelper.pickRepresentativeFace(a, localNormalInA, closestOnAInA, boundingPlaneEpsilon);
        Matrix3x3.transform(a.boundingPlaneNormals[faceIndexA], rA, faceNormalA);
        int faceIndexB = ConvexHullTestHelper.pickRepresentativeFace(b, localNormal, closestOnB, boundingPlaneEpsilon);
        Vector3 faceNormalB = b.boundingPlaneNormals[faceIndexB];
        Helpers.buildOrthonormalBasis(faceNormalB, bFaceX, bFaceY);

        int countA = a.faceVertexCount(faceIndexA), countB = b.faceVertexCount(faceIndexB);
        ensureCache(countA);
        Matrix3x3.transform(a.points[a.faceVertex(faceIndexA, countA - 1)], rA, previousVertexA).add(localOffsetA);
        for (int i = 0; i < countA; ++i) {
            cachedMaximumContainmentDot[i] = -Float.MAX_VALUE;
            Vector3 vertex = Matrix3x3.transform(a.points[a.faceVertex(faceIndexA, i)], rA, cachedVertex[i]).add(localOffsetA);
            cachedEdgePlaneNormal[i].cross(localNormal, scratch.sub(vertex, previousVertexA));
            previousVertexA.set(vertex);
        }
        int maximumCandidateCount = Math.max(Math.max(countA, countB), Math.min(countA * 2, countB * 2));
        candidates.ensureCapacity(maximumCandidateCount);
        candidates.clear();
        int previousIndexB = b.faceVertex(faceIndexB, countB - 1);
        Vector3 bFaceOrigin = b.points[previousIndexB];
        Vector3 previousVertexB = bFaceOrigin;
        for (int faceVertexIndexB = 0; faceVertexIndexB < countB; ++faceVertexIndexB) {
            int indexB = b.faceVertex(faceIndexB, faceVertexIndexB);
            Vector3 vertexB = b.points[indexB];
            edgeOffsetB.sub(vertexB, previousVertexB);
            edgePlaneNormalB.cross(edgeOffsetB, localNormal);
            float latestEntry = -Float.MAX_VALUE, earliestExit = Float.MAX_VALUE;
            for (int faceVertexIndexA = 0; faceVertexIndexA < countA; ++faceVertexIndexA) {
                toEdgeA.sub(cachedVertex[faceVertexIndexA], previousVertexB);
                // A vertices outside any of B's edge planes aren't contained by B's face.
                float containmentDot = Vector3.dot(toEdgeA, edgePlaneNormalB);
                if (cachedMaximumContainmentDot[faceVertexIndexA] < containmentDot)
                    cachedMaximumContainmentDot[faceVertexIndexA] = containmentDot;
                Vector3 edgePlaneNormalA = cachedEdgePlaneNormal[faceVertexIndexA];
                float numerator = Vector3.dot(toEdgeA, edgePlaneNormalA);
                float denominator = Vector3.dot(edgePlaneNormalA, edgeOffsetB);
                if (denominator < 0) {
                    if (numerator < latestEntry * denominator)
                        latestEntry = numerator / denominator;
                } else if (denominator > 0) {
                    if (numerator < earliestExit * denominator)
                        earliestExit = numerator / denominator;
                } else if (numerator < 0) {
                    earliestExit = -Float.MAX_VALUE;
                    latestEntry = Float.MAX_VALUE;
                }
            }
            if (latestEntry <= earliestExit) {
                latestEntry = latestEntry < 0 ? 0 : latestEntry;
                earliestExit = earliestExit > 1 ? 1 : earliestExit;
                int baseFeatureId = (previousIndexB ^ indexB) << 8;
                if (earliestExit >= latestEntry && candidates.count < maximumCandidateCount) {
                    point.set(previousVertexB).addScaled(edgeOffsetB, earliestExit).sub(bFaceOrigin);
                    candidates.add(Vector3.dot(point, bFaceX), Vector3.dot(point, bFaceY), baseFeatureId + indexB);
                }
                if (latestEntry < earliestExit && latestEntry > 0 && candidates.count < maximumCandidateCount) {
                    point.set(previousVertexB).addScaled(edgeOffsetB, latestEntry).sub(bFaceOrigin);
                    candidates.add(Vector3.dot(point, bFaceX), Vector3.dot(point, bFaceY), baseFeatureId + previousIndexB);
                }
            }
            previousIndexB = indexB;
            previousVertexB = vertexB;
        }
        // A face vertices contained by B's face, projected onto B's face along the normal.
        float inverseLocalNormalDotFaceNormalB = 1f / Vector3.dot(localNormal, faceNormalB);
        for (int i = 0; i < countA && candidates.count < maximumCandidateCount; ++i) {
            if (cachedMaximumContainmentDot[i] <= 0) {
                point.sub(cachedVertex[i], bFaceOrigin);
                float distance = Vector3.dot(point, faceNormalB) * inverseLocalNormalDotFaceNormalB;
                point.addScaled(localNormal, -distance);
                candidates.add(Vector3.dot(bFaceX, point), Vector3.dot(bFaceY, point), i);
            }
        }
        candidates.reduceInto(faceNormalA, 1f / Vector3.dot(faceNormalA, localNormal), cachedVertex[0], bFaceOrigin, bFaceX, bFaceY,
                epsilonScale, depthThreshold, setup.worldRB, offsetB, manifold);
    }
}
