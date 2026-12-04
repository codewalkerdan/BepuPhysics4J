package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of CapsuleConvexHullTester: the depth refiner gives the normal, then the capsule's axis is clipped against the
 * edge planes of the representative hull face to get up to two contacts.
 */
public final class CapsuleConvexHullTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CapsuleConvexHullTester();
    }

    private final DepthRefiner<ConvexHull, Capsule> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.CAPSULE);
    private final ConvexHullTestHelper setup = new ConvexHullTestHelper();
    private final Vector3 localNormal = new Vector3(), closestOnHull = new Vector3(), edgeOffset = new Vector3(), edgePlaneNormal = new Vector3();
    private final Vector3 capsuleToEdge = new Vector3(), localOffset0 = new Vector3(), localOffset1 = new Vector3(), aToPointOnHullFace = new Vector3();
    private final Vector3 scratch = new Vector3(), contact = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Capsule a = (Capsule) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        setup.setup(offsetB, orientationA, orientationB);
        Vector3 localCapsuleAxis = setup.rA.y;
        Vector3 localOffsetA = setup.localOffsetA;
        float epsilonScale = Math.min(a.radius, b.estimateEpsilonScale());
        float depthThreshold = -speculativeMargin;
        refiner.findMinimumDepth(b, a, localOffsetA, setup.rA, setup.initialNormal, 1e-5f * epsilonScale, depthThreshold, 25);
        float depth = refiner.depth;
        localNormal.set(refiner.normal);
        closestOnHull.set(refiner.witnessOnA);
        Matrix3x3.transform(localNormal, setup.worldRB, manifold.normal);
        if (depth < depthThreshold)
            return;

        int faceIndex = ConvexHullTestHelper.pickRepresentativeFace(b, localNormal, closestOnHull, 1e-3f * epsilonScale);
        Vector3 faceNormal = b.boundingPlaneNormals[faceIndex];
        int vertexCount = b.faceVertexCount(faceIndex);
        Vector3 previousVertex = b.points[b.faceVertex(faceIndex, vertexCount - 1)];
        float latestEntryNumerator = Float.MAX_VALUE, latestEntryDenominator = -1;
        float earliestExitNumerator = Float.MAX_VALUE, earliestExitDenominator = 1;
        final float min = 1e-5f, max = 3e-4f, inverseSpan = 1f / (max - min);
        for (int i = 0; i < vertexCount; ++i) {
            Vector3 vertex = b.points[b.faceVertex(faceIndex, i)];
            edgeOffset.sub(vertex, previousVertex);
            edgePlaneNormal.cross(edgeOffset, localNormal);
            capsuleToEdge.sub(previousVertex, localOffsetA);
            float numerator = Vector3.dot(capsuleToEdge, edgePlaneNormal);
            float denominator = Vector3.dot(edgePlaneNormal, localCapsuleAxis);
            previousVertex = vertex;
            // Edges nearly parallel to the capsule axis shouldn't restrict the interval; blend them out.
            float edgePlaneNormalLengthSquared = edgePlaneNormal.lengthSquared();
            float denominatorSquared = denominator * denominator;
            if (denominatorSquared > min * edgePlaneNormalLengthSquared) {
                if (denominatorSquared < max * edgePlaneNormalLengthSquared) {
                    float restrictWeight = Math.max(0, Math.min(1, (denominatorSquared / edgePlaneNormalLengthSquared - min) * inverseSpan));
                    float unrestrictedNumerator = a.halfLength * denominator;
                    if (denominator < 0)
                        unrestrictedNumerator = -unrestrictedNumerator;
                    numerator = restrictWeight * numerator + (1 - restrictWeight) * unrestrictedNumerator;
                }
                if (denominator < 0) {
                    if (numerator * latestEntryDenominator > latestEntryNumerator * denominator) {
                        latestEntryNumerator = numerator;
                        latestEntryDenominator = denominator;
                    }
                } else if (numerator * earliestExitDenominator < earliestExitNumerator * denominator) {
                    earliestExitNumerator = numerator;
                    earliestExitDenominator = denominator;
                }
            }
        }
        float tEntry = Math.max(-a.halfLength, Math.min(a.halfLength, latestEntryNumerator / latestEntryDenominator));
        float tExit = Math.max(-a.halfLength, Math.min(a.halfLength, earliestExitNumerator / earliestExitDenominator));
        localOffset0.scale(localCapsuleAxis, tEntry);
        localOffset1.scale(localCapsuleAxis, tExit);
        aToPointOnHullFace.add(setup.localOffsetB, closestOnHull);
        float inverseDepthDenominator = 1f / Vector3.dot(faceNormal, localNormal);
        float unexpandedDepth0 = Vector3.dot(scratch.sub(aToPointOnHullFace, localOffset0), faceNormal) * inverseDepthDenominator;
        float unexpandedDepth1 = Vector3.dot(scratch.sub(aToPointOnHullFace, localOffset1), faceNormal) * inverseDepthDenominator;
        float depth0 = a.radius + unexpandedDepth0;
        float depth1 = a.radius + unexpandedDepth1;
        if (depth0 >= depthThreshold) {
            Matrix3x3.transform(localOffset0, setup.worldRB, contact).addScaled(manifold.normal, unexpandedDepth0);
            manifold.add(contact, depth0, 0);
        }
        if (tExit - tEntry > a.halfLength * 1e-3f && depth1 >= depthThreshold) {
            Matrix3x3.transform(localOffset1, setup.worldRB, contact).addScaled(manifold.normal, unexpandedDepth1);
            manifold.add(contact, depth1, 1);
        }
    }
}
