package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.MeshReduction;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of CapsuleTriangleTester. Works in the triangle's local space with the triangle recentered on its centroid;
 * picks the shallowest of the face and the three edge axes, then generates up to two contacts from the edge interval or
 * the capsule axis clipped against the triangle's edge planes.
 */
public final class CapsuleTriangleTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CapsuleTriangleTester();
    }

    /** Results of {@link #testEdge}. */
    private static final class EdgeResult {
        final Vector3 edgeDirection = new Vector3();
        final Vector3 normal = new Vector3();
        float ta, tb, bMin, bMax, depth;

        void set(EdgeResult other) {
            edgeDirection.set(other.edgeDirection);
            normal.set(other.normal);
            ta = other.ta;
            tb = other.tb;
            bMin = other.bMin;
            bMax = other.bMax;
            depth = other.depth;
        }
    }

    private final Matrix3x3 rB = new Matrix3x3();
    private final Vector3 localTriangleCenter = new Vector3(), localOffsetB = new Vector3(), localOffsetA = new Vector3();
    private final Vector3 ta = new Vector3(), tb = new Vector3(), tc = new Vector3();
    private final Vector3 worldCapsuleAxis = new Vector3(), localCapsuleAxis = new Vector3();
    private final Vector3 ab = new Vector3(), ac = new Vector3(), bc = new Vector3(), ca = new Vector3(), faceNormal = new Vector3();
    private final EdgeResult edge = new EdgeResult(), candidate = new EdgeResult();
    private final Vector3 edgeStart = new Vector3(), localNormal = new Vector3();
    private final Vector3 b0 = new Vector3(), b1 = new Vector3();
    private final Vector3 faceCandidate0 = new Vector3(), faceCandidate1 = new Vector3();
    private final Vector3 capsuleTangent = new Vector3(), faceNormalA = new Vector3();
    private final Vector3 localOffsetA0 = new Vector3(), localOffsetA1 = new Vector3();
    private final Vector3 worldOffset = new Vector3();
    private final Vector3 s0 = new Vector3(), s1 = new Vector3(), s2 = new Vector3(), s3 = new Vector3();
    private final float[] clip = new float[2];

    /** Port of CapsuleTriangleTester.TestEdge (triangle vertices ta/tb/tc are relative to the triangle center). */
    private void testEdge(Vector3 triangleNormal, Vector3 edgeStart, Vector3 edgeOffset, Vector3 capsuleCenter, Vector3 capsuleAxis, float capsuleHalfLength, EdgeResult r) {
        // Closest points between the capsule axis segment and the edge segment.
        float edgeLength = edgeOffset.length();
        r.edgeDirection.set(edgeOffset).scale(1f / edgeLength);
        Vector3 offsetB = s0.sub(edgeStart, capsuleCenter);
        float daOffsetB = Vector3.dot(capsuleAxis, offsetB);
        float dbOffsetB = Vector3.dot(r.edgeDirection, offsetB);
        float dadb = Vector3.dot(capsuleAxis, r.edgeDirection);
        r.ta = (daOffsetB - dbOffsetB * dadb) / Math.max(1e-15f, 1 - dadb * dadb);
        r.tb = r.ta * dadb - dbOffsetB;
        float ta0 = Math.max(-capsuleHalfLength, Math.min(capsuleHalfLength, daOffsetB));
        float ta1 = Math.min(capsuleHalfLength, Math.max(-capsuleHalfLength, daOffsetB + edgeLength * dadb));
        float aMin = Math.min(ta0, ta1);
        float aMax = Math.max(ta0, ta1);
        float aOntoBOffset = capsuleHalfLength * Math.abs(dadb);
        r.bMin = Math.max(0, Math.min(edgeLength, -aOntoBOffset - dbOffsetB));
        r.bMax = Math.min(edgeLength, Math.max(0, aOntoBOffset - dbOffsetB));
        r.ta = Math.min(Math.max(r.ta, aMin), aMax);
        r.tb = Math.min(Math.max(r.tb, r.bMin), r.bMax);

        Vector3 closestPointOnCapsule = s1.set(capsuleCenter).addScaled(capsuleAxis, r.ta);
        Vector3 closestPointOnEdge = s2.set(edgeStart).addScaled(r.edgeDirection, r.tb);
        r.normal.sub(closestPointOnCapsule, closestPointOnEdge);
        float normalLengthSquared = r.normal.lengthSquared();
        // Intersecting segments: fall back to the axis-edge cross product, calibrated to point toward the capsule.
        Vector3 fallbackNormal = s3.cross(capsuleAxis, edgeOffset);
        if (Vector3.dot(fallbackNormal, capsuleCenter) < 0)
            fallbackNormal.negate();
        float fallbackNormalLengthSquared = fallbackNormal.lengthSquared();
        if (normalLengthSquared < 1e-13f) {
            r.normal.set(fallbackNormal);
            normalLengthSquared = fallbackNormalLengthSquared;
        }
        if (normalLengthSquared < 1e-13f) {
            // Parallel and intersecting: use the edge's plane normal.
            // DEVIATION: bepu takes this vector's length from the first fallback normal (which is near zero here),
            // producing a huge non-unit normal; this uses the second fallback's own length.
            r.normal.cross(triangleNormal, edgeOffset);
            normalLengthSquared = r.normal.lengthSquared();
        }
        r.normal.scale((float) (1 / Math.sqrt(normalLengthSquared)));
        float nAxis = Vector3.dot(capsuleAxis, r.normal);
        float nCapsuleCenter = Vector3.dot(r.normal, capsuleCenter);
        float extremeOnCapsule = nCapsuleCenter - Math.abs(nAxis) * capsuleHalfLength;
        float na = Vector3.dot(ta, r.normal), nb = Vector3.dot(tb, r.normal), nc = Vector3.dot(tc, r.normal);
        float extremeOnTriangle = Math.max(na, Math.max(nb, nc));
        r.depth = extremeOnTriangle - extremeOnCapsule;
    }

    /** Port of ClipAgainstEdgePlane; writes (entry, exit) along the capsule axis into {@link #clip}. */
    private void clipAgainstEdgePlane(Vector3 edgeStart, Vector3 edgeOffset, Vector3 faceNormal, Vector3 capsuleCenter, Vector3 capsuleAxis) {
        Vector3 edgePlaneNormal = s0.cross(faceNormal, edgeOffset);
        Vector3 edgeToCapsule = s1.sub(capsuleCenter, edgeStart);
        float distance = Vector3.dot(edgeToCapsule, edgePlaneNormal);
        float velocity = Vector3.dot(capsuleAxis, edgePlaneNormal);
        boolean velocityIsPositive = velocity > 0;
        float t = (velocityIsPositive ? -distance : distance) / Math.max(1e-15f, Math.abs(velocity));
        clip[0] = velocityIsPositive ? -Float.MAX_VALUE : t;
        clip[1] = velocityIsPositive ? t : Float.MAX_VALUE;
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Capsule a = (Capsule) shapeA;
        Triangle b = (Triangle) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationB, rB);
        localTriangleCenter.set(b.a).add(b.b).add(b.c).scale(1f / 3f);
        Matrix3x3.transformTranspose(offsetB, rB, localOffsetB).add(localTriangleCenter);
        localOffsetA.set(localOffsetB).negate();
        ta.sub(b.a, localTriangleCenter);
        tb.sub(b.b, localTriangleCenter);
        tc.sub(b.c, localTriangleCenter);
        Quaternion.transformUnitY(orientationA, worldCapsuleAxis);
        Matrix3x3.transformTranspose(worldCapsuleAxis, rB, localCapsuleAxis);

        // Face axis.
        ac.sub(b.c, b.a);
        ab.sub(b.b, b.a);
        faceNormal.cross(ac, ab);
        float faceNormalLength = faceNormal.length();
        faceNormal.scale(1f / faceNormalLength);
        float nDotAxis = Vector3.dot(faceNormal, localCapsuleAxis);
        float capsuleOffsetAlongNormal = Vector3.dot(faceNormal, localOffsetA);
        float faceDepth = a.halfLength * Math.abs(nDotAxis) - capsuleOffsetAlongNormal;

        // Edge axes; ab and ac start at A, bc at B.
        testEdge(faceNormal, ta, ab, localOffsetA, localCapsuleAxis, a.halfLength, edge);
        testEdge(faceNormal, ta, ac, localOffsetA, localCapsuleAxis, a.halfLength, candidate);
        if (candidate.depth < edge.depth)
            edge.set(candidate);
        bc.sub(b.c, b.b);
        testEdge(faceNormal, tb, bc, localOffsetA, localCapsuleAxis, a.halfLength, candidate);
        boolean useBC = candidate.depth < edge.depth;
        edgeStart.set(useBC ? tb : ta);
        if (useBC)
            edge.set(candidate);
        float edgeDepth = edge.depth;

        float depth = Math.min(edgeDepth, faceDepth);
        boolean useEdge = edgeDepth < faceDepth;
        localNormal.set(useEdge ? edge.normal : faceNormal);
        float localNormalDotFaceNormal = Vector3.dot(localNormal, faceNormal);
        boolean collidingWithSolidSide = localNormalDotFaceNormal >= Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD;
        boolean nondegenerate = Triangle.isNondegenerate(ab.lengthSquared(), ac.lengthSquared(), faceNormalLength);
        float negativeMargin = -speculativeMargin;
        boolean allowContacts = depth + a.radius >= negativeMargin && collidingWithSolidSide && nondegenerate;
        if (!allowContacts)
            return;

        int contactCount;
        if (useEdge) {
            // Edge contacts: blend between the closest point and the whole overlap interval as the capsule axis
            // becomes parallel to the edge plane.
            Vector3 planeNormal = s0.cross(edge.edgeDirection, edge.normal);
            float planeNormalLengthSquared = planeNormal.lengthSquared();
            float numeratorUnsquared = Vector3.dot(localCapsuleAxis, planeNormal);
            float squaredAngle = planeNormalLengthSquared < 1e-10f ? 0 : numeratorUnsquared * numeratorUnsquared / planeNormalLengthSquared;
            final float lowerThresholdAngle = 0.01f;
            final float upperThresholdAngle = 0.05f;
            final float lowerThreshold = lowerThresholdAngle * lowerThresholdAngle;
            final float upperThreshold = upperThresholdAngle * upperThresholdAngle;
            float intervalWeight = Math.max(0, Math.min(1, (upperThreshold - squaredAngle) * (1f / (upperThreshold - lowerThreshold))));
            float weightedTb = edge.tb - edge.tb * intervalWeight;
            float bMin = intervalWeight * edge.bMin + weightedTb;
            float bMax = intervalWeight * edge.bMax + weightedTb;
            b0.set(edgeStart).addScaled(edge.edgeDirection, bMin);
            b1.set(edgeStart).addScaled(edge.edgeDirection, bMax);
            contactCount = bMax > bMin ? 2 : 1;
        } else {
            contactCount = 0;
        }
        if (contactCount <= 1) {
            // Clip the capsule axis against the triangle's edge planes.
            clipAgainstEdgePlane(ta, ab, faceNormal, localOffsetA, localCapsuleAxis);
            float abEntry = clip[0], abExit = clip[1];
            clipAgainstEdgePlane(tb, bc, faceNormal, localOffsetA, localCapsuleAxis);
            float bcEntry = clip[0], bcExit = clip[1];
            ca.set(ac).negate();
            clipAgainstEdgePlane(ta, ca, faceNormal, localOffsetA, localCapsuleAxis);
            float caEntry = clip[0], caExit = clip[1];
            float triangleIntervalMin = Math.max(abEntry, Math.max(bcEntry, caEntry));
            float triangleIntervalMax = Math.min(abExit, Math.min(bcExit, caExit));
            float overlapIntervalMin = Math.max(triangleIntervalMin, -a.halfLength);
            float overlapIntervalMax = Math.min(triangleIntervalMax, a.halfLength);
            boolean intervalIsValidForSecondContact = overlapIntervalMax >= overlapIntervalMin;
            overlapIntervalMin = Math.min(overlapIntervalMin, a.halfLength);
            overlapIntervalMax = Math.max(overlapIntervalMax, -a.halfLength);

            Vector3 clippedOnA0 = s0.set(localOffsetA).addScaled(localCapsuleAxis, overlapIntervalMin);
            float distanceAlongNormalA0 = Vector3.dot(clippedOnA0, faceNormal);
            faceCandidate0.set(clippedOnA0).addScaled(faceNormal, -distanceAlongNormalA0);
            Vector3 clippedOnA1 = s1.set(localOffsetA).addScaled(localCapsuleAxis, overlapIntervalMax);
            float distanceAlongNormalA1 = Vector3.dot(clippedOnA1, faceNormal);
            faceCandidate1.set(clippedOnA1).addScaled(faceNormal, -distanceAlongNormalA1);

            // Face contacts only when there are no edge contacts and the capsule is above the face.
            if (contactCount == 0 && capsuleOffsetAlongNormal >= 0) {
                b0.set(faceCandidate0);
                b1.set(faceCandidate1);
                contactCount = 2;
            }
            // A single edge contact can get a second one from the face interval end farther from it.
            boolean useFaceContact1ForSecondContact = Math.abs(overlapIntervalMax - edge.ta) > Math.abs(overlapIntervalMin - edge.ta);
            float secondContactDistanceAlongNormal = useFaceContact1ForSecondContact ? distanceAlongNormalA1 : distanceAlongNormalA0;
            if (intervalIsValidForSecondContact && contactCount == 1 && secondContactDistanceAlongNormal > 0) {
                b1.set(useFaceContact1ForSecondContact ? faceCandidate1 : faceCandidate0);
                contactCount = 2;
            }
        }

        // Depths along the contact normal: cast the triangle points onto the capsule's axis plane facing the normal.
        capsuleTangent.cross(localNormal, localCapsuleAxis);
        faceNormalA.cross(capsuleTangent, localCapsuleAxis);
        float faceNormalADotLocalNormal = Vector3.dot(faceNormalA, localNormal);
        float inverseFaceNormalADotLocalNormal = 1f / faceNormalADotLocalNormal;
        float t0 = Vector3.dot(s0.set(localOffsetB).add(b0), faceNormalA) * inverseFaceNormalADotLocalNormal;
        float t1 = Vector3.dot(s1.set(localOffsetB).add(b1), faceNormalA) * inverseFaceNormalADotLocalNormal;
        float depth0 = a.radius + t0;
        float depth1 = a.radius + t1;
        // Axis parallel to the normal: one contact at the deepest depth.
        boolean collapse = Math.abs(faceNormalADotLocalNormal) < 1e-7f;
        if (collapse)
            depth0 = a.radius + depth;
        boolean contact0Exists = contactCount > 0 && depth0 > negativeMargin;
        boolean contact1Exists = contactCount == 2 && !collapse && depth1 > negativeMargin;

        localOffsetA0.sub(b0, localOffsetA);
        localOffsetA1.sub(b1, localOffsetA);
        boolean flipFeatureIds = Vector3.dot(localOffsetA1, localCapsuleAxis) < Vector3.dot(localOffsetA0, localCapsuleAxis);
        int faceFlag = localNormalDotFaceNormal >= MeshReduction.MINIMUM_DOT_FOR_FACE_COLLISION ? MeshReduction.FACE_COLLISION_FLAG : 0;
        int featureId0 = (flipFeatureIds ? 1 : 0) + faceFlag;
        int featureId1 = flipFeatureIds ? 0 : 1;
        Matrix3x3.transform(localNormal, rB, manifold.normal);
        if (contact0Exists) {
            Matrix3x3.transform(localOffsetA0, rB, worldOffset);
            manifold.add(worldOffset, depth0, featureId0);
        }
        if (contact1Exists) {
            Matrix3x3.transform(localOffsetA1, rB, worldOffset);
            manifold.add(worldOffset, depth1, featureId1);
        }
    }
}
