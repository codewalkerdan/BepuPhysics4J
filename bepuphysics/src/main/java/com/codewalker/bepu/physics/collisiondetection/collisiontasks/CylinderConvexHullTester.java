package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.DepthRefiner;
import com.codewalker.bepu.physics.collisiondetection.SupportFinder;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of CylinderConvexHullTester. When the normal is near the cylinder axis, the hull face is projected onto the
 * cylinder cap and clipped against the cap circle (plus interior cap points inside the face); otherwise the cylinder's
 * side line is clipped against the hull face's edge planes. Contacts end up on the hull's surface.
 */
public final class CylinderConvexHullTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CylinderConvexHullTester();
    }

    private final DepthRefiner<ConvexHull, Cylinder> refiner = new DepthRefiner<>(SupportFinder.CONVEX_HULL, SupportFinder.CYLINDER);
    private final ConvexHullTestHelper setup = new ConvexHullTestHelper();
    private final ManifoldCandidates candidates = new ManifoldCandidates(16);
    private final Vector3 localNormal = new Vector3(), closestOnHull = new Vector3(), closestOnCylinder = new Vector3(), localNormalInA = new Vector3();
    private final Vector3 capCenter = new Vector3(), scratch = new Vector3(), cylinderLocalToClosest = new Vector3(), sideEdgeCenter = new Vector3();
    private final Vector3 edgeOffset = new Vector3(), edgePlaneNormal = new Vector3(), localPoint = new Vector3(), contact = new Vector3();
    private final float[] interiorX = new float[4], interiorY = new float[4], maximumInteriorContainmentDots = new float[4];
    private float projectedX, projectedY, tMin, tMax;

    /**
     * Projects a hull point along the normal onto the cap plane, in cap tangent coordinates. Deviation: bepu's version
     * subtracts {@code localNormal * t}, which moves the point away from the cap plane (CylinderPairTester.ProjectOntoCapA,
     * the same helper, adds it). The error grows as the normal tilts away from the axis, putting contacts in the wrong
     * place with depths deeper than the actual penetration.
     */
    private void projectOntoCap(Matrix3x3 cylinderOrientation, float inverseLocalNormalDotAY, Vector3 point) {
        scratch.sub(capCenter, point);
        float t = Vector3.dot(scratch, cylinderOrientation.y) * inverseLocalNormalDotAY;
        // capCenterToProjectedPoint = point + localNormal * t - capCenter
        scratch.set(point).addScaled(localNormal, t).sub(capCenter);
        projectedX = Vector3.dot(scratch, cylinderOrientation.x);
        projectedY = Vector3.dot(scratch, cylinderOrientation.z);
    }

    /** Port of CylinderConvexHullTester.IntersectLineCircle (note: only clamps tMin below and tMax above). */
    private boolean intersectLineCircle(float positionX, float positionY, float directionX, float directionY, float radius) {
        float a = directionX * directionX + directionY * directionY;
        float inverseA = 1f / a;
        float b = positionX * directionX + positionY * directionY;
        float c = positionX * positionX + positionY * positionY - radius * radius;
        float d = b * b - a * c;
        if (d < 0) {
            tMin = tMax = 0;
            return false;
        }
        float tOffset = (float) Math.sqrt(d) * inverseA;
        float tBase = -b * inverseA;
        if (a < 1e-12f && a > -1e-12f) {
            tMin = tBase;
            tMax = tBase;
        } else {
            tMin = tBase - tOffset;
            tMax = tBase + tOffset;
        }
        if (tMin < 0)
            tMin = 0;
        if (tMax > 1)
            tMax = 1;
        return true;
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Cylinder a = (Cylinder) shapeA;
        ConvexHull b = (ConvexHull) shapeB;
        manifold.count = 0;
        setup.setup(offsetB, orientationA, orientationB);
        Matrix3x3 rA = setup.rA;
        Vector3 localOffsetA = setup.localOffsetA;
        float epsilonScale = Math.min(Math.max(a.halfLength, a.radius), b.estimateEpsilonScale());
        float depthThreshold = -speculativeMargin;
        refiner.findMinimumDepth(b, a, localOffsetA, rA, setup.initialNormal, 1e-5f * epsilonScale, depthThreshold, 25);
        float depth = refiner.depth;
        localNormal.set(refiner.normal);
        closestOnHull.set(refiner.witnessOnA);
        Matrix3x3.transform(localNormal, setup.worldRB, manifold.normal);
        if (depth < depthThreshold)
            return;

        closestOnCylinder.set(closestOnHull).addScaled(localNormal, -depth);
        Matrix3x3.transformTranspose(localNormal, rA, localNormalInA);
        float inverseLocalNormalDotCapNormal = 1f / localNormalInA.y;
        boolean useCap = Math.abs(localNormalInA.y) > 0.70710678118f;
        int faceIndex = ConvexHullTestHelper.pickRepresentativeFace(b, localNormal, closestOnHull, 1e-3f * epsilonScale);
        Vector3 hullFaceNormal = b.boundingPlaneNormals[faceIndex];
        int vertexCount = b.faceVertexCount(faceIndex);
        int previousIndex = b.faceVertex(faceIndex, vertexCount - 1);
        Vector3 hullFaceOrigin = b.points[previousIndex];
        if (useCap) {
            boolean useBottom = localNormalInA.y > 0;
            capCenter.scale(rA.y, useBottom ? -a.halfLength : a.halfLength).add(localOffsetA);
            Matrix3x3.transformTranspose(scratch.sub(closestOnCylinder, localOffsetA), rA, cylinderLocalToClosest);
            BoxCylinderTester.generateInteriorPoints(a, localNormalInA, cylinderLocalToClosest, interiorX, interiorY);
            int maximumCandidateCount = Math.max(4, vertexCount * 2);
            candidates.ensureCapacity(maximumCandidateCount);
            candidates.clear();
            projectOntoCap(rA, inverseLocalNormalDotCapNormal, hullFaceOrigin);
            float previousX = projectedX, previousY = projectedY;
            for (int k = 0; k < 4; ++k)
                maximumInteriorContainmentDots[k] = 0;
            for (int i = 0; i < vertexCount; ++i) {
                int index = b.faceVertex(faceIndex, i);
                projectOntoCap(rA, inverseLocalNormalDotCapNormal, b.points[index]);
                float vertexX = projectedX, vertexY = projectedY;
                float edgeX = vertexX - previousX, edgeY = vertexY - previousY;
                for (int k = 0; k < 4; ++k) {
                    float containmentDot = (interiorX[k] - previousX) * edgeY - (interiorY[k] - previousY) * edgeX;
                    // The projected face winding flips depending on which cap is used.
                    if (inverseLocalNormalDotCapNormal > 0)
                        containmentDot = -containmentDot;
                    maximumInteriorContainmentDots[k] = Math.max(containmentDot, maximumInteriorContainmentDots[k]);
                }
                if (intersectLineCircle(previousX, previousY, edgeX, edgeY, a.radius)) {
                    int baseFeatureId = (previousIndex ^ index) << 8;
                    if (tMax >= tMin && candidates.count < maximumCandidateCount)
                        candidates.add(previousX + edgeX * tMax, previousY + edgeY * tMax, baseFeatureId + index);
                    if (tMin < tMax && tMin > 0 && candidates.count < maximumCandidateCount)
                        candidates.add(previousX + edgeX * tMin, previousY + edgeY * tMin, baseFeatureId + previousIndex);
                }
                previousIndex = index;
                previousX = vertexX;
                previousY = vertexY;
            }
            for (int k = 0; k < 4 && candidates.count < maximumCandidateCount; ++k) {
                if (maximumInteriorContainmentDots[k] <= 0)
                    candidates.add(interiorX[k], interiorY[k], k);
            }
            candidates.reduceInto(hullFaceNormal, -1f / Vector3.dot(localNormal, hullFaceNormal), hullFaceOrigin, capCenter, rA.x, rA.z,
                    epsilonScale, depthThreshold, setup.worldRB, offsetB, manifold);
        } else {
            Vector3 cylinderEdgeAxis = rA.y;
            float alongAxis = Vector3.dot(scratch.sub(closestOnCylinder, localOffsetA), cylinderEdgeAxis);
            sideEdgeCenter.set(closestOnCylinder).addScaled(cylinderEdgeAxis, -alongAxis);
            Vector3 previousVertex = hullFaceOrigin;
            float latestEntryNumerator = Float.MAX_VALUE, latestEntryDenominator = -1;
            float earliestExitNumerator = Float.MAX_VALUE, earliestExitDenominator = 1;
            final float min = 1e-5f, max = 3e-4f, inverseSpan = 1f / (max - min);
            for (int i = 0; i < vertexCount; ++i) {
                Vector3 vertex = b.points[b.faceVertex(faceIndex, i)];
                edgeOffset.sub(vertex, previousVertex);
                edgePlaneNormal.cross(edgeOffset, localNormal);
                float numerator = Vector3.dot(scratch.sub(previousVertex, sideEdgeCenter), edgePlaneNormal);
                float denominator = Vector3.dot(edgePlaneNormal, cylinderEdgeAxis);
                previousVertex = vertex;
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
            float halfLength = a.halfLength;
            float latestEntry = Math.max(-halfLength, Math.min(halfLength, latestEntryNumerator / latestEntryDenominator));
            float earliestExit = Math.max(-halfLength, Math.min(halfLength, earliestExitNumerator / earliestExitDenominator));
            float inverseDepthDenominator = 1f / Vector3.dot(hullFaceNormal, localNormal);
            insertContact(cylinderEdgeAxis, earliestExit, hullFaceOrigin, hullFaceNormal, inverseDepthDenominator, offsetB, 0, manifold);
            if (earliestExit - latestEntry > halfLength * 1e-3f)
                insertContact(cylinderEdgeAxis, latestEntry, hullFaceOrigin, hullFaceNormal, inverseDepthDenominator, offsetB, 1, manifold);
        }
        // Move the contacts from the cylinder's surface onto the hull's.
        for (int i = 0; i < manifold.count; ++i) {
            ConvexContactManifold.Contact c = manifold.contacts[i];
            c.offset.addScaled(manifold.normal, c.depth);
        }
    }

    private void insertContact(Vector3 cylinderEdgeAxis, float t, Vector3 hullFaceOrigin, Vector3 hullFaceNormal, float inverseDepthDenominator,
                               Vector3 offsetB, int featureId, ConvexContactManifold manifold) {
        localPoint.set(sideEdgeCenter).addScaled(cylinderEdgeAxis, t);
        float contactDepth = Vector3.dot(scratch.sub(hullFaceOrigin, localPoint), hullFaceNormal) * inverseDepthDenominator;
        Matrix3x3.transform(localPoint, setup.worldRB, contact).add(offsetB);
        manifold.add(contact, contactDepth, featureId);
    }
}
