package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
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
 * Port of BoxConvexHullTester: the depth refiner gives the normal, then the representative hull face is clipped against
 * the box face's edge planes (and box face vertices inside the hull face are added), and the candidates are reduced.
 */
public final class BoxConvexHullTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new BoxConvexHullTester();
    }

    private final DepthRefiner<ConvexHull, Box> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.BOX);
    private final ConvexHullTestHelper setup = new ConvexHullTestHelper();
    private final ManifoldCandidates candidates = new ManifoldCandidates(16);
    private final Vector3 localNormal = new Vector3(), closestOnHull = new Vector3(), localNormalInA = new Vector3();
    private final Vector3 boxFaceNormal = new Vector3(), boxFaceX = new Vector3(), boxFaceY = new Vector3(), boxFaceCenter = new Vector3();
    private final Vector3 xOffset = new Vector3(), yOffset = new Vector3();
    private final Vector3 hullFaceX = new Vector3(), hullFaceY = new Vector3();
    private final Vector3 hullEdgeOffset = new Vector3(), hullEdgePlaneNormal = new Vector3(), toBoxEdge = new Vector3(), point = new Vector3();
    // Box face edges: start vertex, direction and edge plane normal (edge direction x normal).
    private final Vector3[] boxEdgeStart = {new Vector3(), new Vector3(), new Vector3(), new Vector3()};
    private final Vector3[] boxEdgeDirection = {new Vector3(), new Vector3(), new Vector3(), new Vector3()};
    private final Vector3[] boxEdgePlaneNormal = {new Vector3(), new Vector3(), new Vector3(), new Vector3()};
    private final float[] maximumVertexContainmentDots = new float[4];

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Box a = (Box) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        setup.setup(offsetB, orientationA, orientationB);
        Matrix3x3 rA = setup.rA;
        float epsilonScale = Math.min(Math.max(a.halfWidth, Math.max(a.halfHeight, a.halfLength)), b.estimateEpsilonScale());
        float depthThreshold = -speculativeMargin;
        refiner.findMinimumDepth(b, a, setup.localOffsetA, rA, setup.initialNormal, 1e-5f * epsilonScale, depthThreshold, 25);
        localNormal.set(refiner.normal);
        closestOnHull.set(refiner.witnessOnA);
        Matrix3x3.transform(localNormal, setup.worldRB, manifold.normal);
        if (refiner.depth < depthThreshold)
            return;

        // Box face most aligned with the normal, facing the hull.
        Matrix3x3.transformTranspose(localNormal, rA, localNormalInA);
        float absX = Math.abs(localNormalInA.x), absY = Math.abs(localNormalInA.y), absZ = Math.abs(localNormalInA.z);
        boolean useX = absX > absY && absX > absZ;
        boolean useY = !useX && absY > absZ;
        boxFaceNormal.set(useX ? rA.x : useY ? rA.y : rA.z);
        boxFaceX.set(useX ? rA.y : useY ? rA.z : rA.x);
        boxFaceY.set(useX ? rA.z : useY ? rA.x : rA.y);
        boolean negateFace = useX ? localNormalInA.x > 0 : useY ? localNormalInA.y > 0 : localNormalInA.z > 0;
        if (negateFace)
            boxFaceNormal.negate();
        else
            boxFaceX.negate();
        float boxFaceHalfWidth = useX ? a.halfHeight : useY ? a.halfLength : a.halfWidth;
        float boxFaceHalfHeight = useX ? a.halfLength : useY ? a.halfWidth : a.halfHeight;
        float boxFaceNormalOffset = useX ? a.halfWidth : useY ? a.halfHeight : a.halfLength;
        boxFaceCenter.scale(boxFaceNormal, boxFaceNormalOffset).add(setup.localOffsetA);
        xOffset.scale(boxFaceX, boxFaceHalfWidth);
        yOffset.scale(boxFaceY, boxFaceHalfHeight);
        // Edges in order v00 -> v10 -> v11 -> v01.
        boxEdgeStart[0].sub(boxFaceCenter, xOffset).sub(yOffset);
        boxEdgeStart[1].add(boxFaceCenter, xOffset).sub(yOffset);
        boxEdgeStart[2].add(boxFaceCenter, xOffset).add(yOffset);
        boxEdgeStart[3].sub(boxFaceCenter, xOffset).add(yOffset);
        boxEdgeDirection[0].set(boxFaceX);
        boxEdgeDirection[1].set(boxFaceY);
        boxEdgeDirection[2].set(boxFaceX).negate();
        boxEdgeDirection[3].set(boxFaceY).negate();
        for (int k = 0; k < 4; ++k)
            boxEdgePlaneNormal[k].cross(boxEdgeDirection[k], localNormal);

        int faceIndex = ConvexHullTestHelper.pickRepresentativeFace(b, localNormal, closestOnHull, 1e-3f * epsilonScale);
        Vector3 hullFaceNormal = b.boundingPlaneNormals[faceIndex];
        int vertexCount = b.faceVertexCount(faceIndex);
        int maximumContactCount = Math.max(8, vertexCount);
        candidates.ensureCapacity(maximumContactCount);
        candidates.clear();
        int previousIndex = b.faceVertex(faceIndex, vertexCount - 1);
        Vector3 hullFaceOrigin = b.points[previousIndex];
        Vector3 previousVertex = hullFaceOrigin;
        Helpers.buildOrthonormalBasis(hullFaceNormal, hullFaceX, hullFaceY);
        for (int k = 0; k < 4; ++k)
            maximumVertexContainmentDots[k] = 0;
        for (int i = 0; i < vertexCount; ++i) {
            int index = b.faceVertex(faceIndex, i);
            Vector3 vertex = b.points[index];
            hullEdgeOffset.sub(vertex, previousVertex);
            hullEdgePlaneNormal.cross(hullEdgeOffset, localNormal);
            float latestEntry = -Float.MAX_VALUE, earliestExit = Float.MAX_VALUE;
            for (int k = 0; k < 4; ++k) {
                toBoxEdge.sub(boxEdgeStart[k], previousVertex);
                // Box vertices outside any hull edge plane can't be contacts.
                maximumVertexContainmentDots[k] = Math.max(maximumVertexContainmentDots[k], Vector3.dot(hullEdgePlaneNormal, toBoxEdge));
                // Clip the hull edge against the box edge plane.
                float numerator = Vector3.dot(toBoxEdge, boxEdgePlaneNormal[k]);
                float denominator = Vector3.dot(boxEdgePlaneNormal[k], hullEdgeOffset);
                float intersection = numerator / denominator;
                if (denominator < 0) {
                    if (intersection > latestEntry)
                        latestEntry = intersection;
                } else if (denominator > 0) {
                    if (intersection < earliestExit)
                        earliestExit = intersection;
                } else if (numerator < 0) {
                    // Parallel and outside.
                    earliestExit = -Float.MAX_VALUE;
                    latestEntry = Float.MAX_VALUE;
                }
            }
            latestEntry = latestEntry < 0 ? 0 : latestEntry;
            earliestExit = earliestExit > 1 ? 1 : earliestExit;
            int baseFeatureId = (previousIndex ^ index) << 8;
            if (earliestExit >= latestEntry && candidates.count < maximumContactCount) {
                point.set(previousVertex).addScaled(hullEdgeOffset, earliestExit).sub(hullFaceOrigin);
                candidates.add(Vector3.dot(point, hullFaceX), Vector3.dot(point, hullFaceY), baseFeatureId + index);
            }
            if (latestEntry < earliestExit && latestEntry > 0 && candidates.count < maximumContactCount) {
                point.set(previousVertex).addScaled(hullEdgeOffset, latestEntry).sub(hullFaceOrigin);
                candidates.add(Vector3.dot(point, hullFaceX), Vector3.dot(point, hullFaceY), baseFeatureId + previousIndex);
            }
            previousIndex = index;
            previousVertex = vertex;
        }
        // Box face vertices contained by the hull face, projected onto the hull face along the normal.
        float inverseProjectionDenominator = 1f / Vector3.dot(hullFaceNormal, localNormal);
        for (int k = 0; k < 4 && candidates.count < maximumContactCount; ++k) {
            if (maximumVertexContainmentDots[k] <= 0) {
                point.sub(boxEdgeStart[k], hullFaceOrigin);
                float t = Vector3.dot(point, hullFaceNormal) * inverseProjectionDenominator;
                point.addScaled(localNormal, -t);
                candidates.add(Vector3.dot(point, hullFaceX), Vector3.dot(point, hullFaceY), k);
            }
        }
        candidates.reduceInto(boxFaceNormal, 1f / Vector3.dot(boxFaceNormal, localNormal), boxFaceCenter, hullFaceOrigin, hullFaceX, hullFaceY,
                epsilonScale, depthThreshold, setup.worldRB, offsetB, manifold);
    }
}
