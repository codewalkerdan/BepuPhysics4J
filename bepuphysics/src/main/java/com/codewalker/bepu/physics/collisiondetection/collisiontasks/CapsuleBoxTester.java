package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of CapsuleBoxTester. The C# version calls the edge test with swizzled component references; here the edge test
 * takes swizzled scalars and writes swizzled outputs into fields, which the caller unswizzles.
 */
public final class CapsuleBoxTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new CapsuleBoxTester();
    }

    private final Quaternion toLocalB = new Quaternion();
    private final Quaternion boxLocalOrientationA = new Quaternion();
    private final Vector3 localOffsetA = new Vector3();
    private final Vector3 capsuleAxis = new Vector3();
    private final Matrix3x3 orientationMatrixB = new Matrix3x3();
    private final Vector3 localNormal = new Vector3();
    private final Vector3 scratch = new Vector3();

    // Outputs of testAndRefineBoxEdge, in the swizzled frame of the call.
    private float edgeTa, edgeDepth, edgeNX, edgeNY, edgeNZ;

    private void testAndRefineBoxEdge(float offsetAX, float offsetAY, float offsetAZ,
                                      float capsuleAxisX, float capsuleAxisY, float capsuleAxisZ,
                                      float capsuleHalfLength, float boxEdgeCenterX, float boxEdgeCenterY,
                                      float boxHalfWidth, float boxHalfHeight, float boxHalfLength) {
        // TestBoxEdge: closest points between the capsule axis and the box edge along local z.
        float abX = boxEdgeCenterX - offsetAX;
        float abY = boxEdgeCenterY - offsetAY;
        float daOffsetB = capsuleAxisX * abX + capsuleAxisY * abY - capsuleAxisZ * offsetAZ;
        float ta = (daOffsetB + offsetAZ * capsuleAxisZ) / Math.max(1e-15f, 1f - capsuleAxisZ * capsuleAxisZ);
        float tb = ta * capsuleAxisZ + offsetAZ;
        float absdadb = Math.abs(capsuleAxisZ);
        float bOntoAOffset = boxHalfLength * absdadb;
        float aOntoBOffset = capsuleHalfLength * absdadb;
        float taMin = Math.max(-capsuleHalfLength, Math.min(capsuleHalfLength, daOffsetB - bOntoAOffset));
        float taMax = Math.min(capsuleHalfLength, Math.max(-capsuleHalfLength, daOffsetB + bOntoAOffset));
        float bMin = Math.max(-boxHalfLength, Math.min(boxHalfLength, offsetAZ - aOntoBOffset));
        float bMax = Math.min(boxHalfLength, Math.max(-boxHalfLength, offsetAZ + aOntoBOffset));
        ta = Math.min(Math.max(ta, taMin), taMax);
        tb = Math.min(Math.max(tb, bMin), bMax);
        float closestX = ta * capsuleAxisX + offsetAX;
        float closestY = ta * capsuleAxisY + offsetAY;
        float closestZ = ta * capsuleAxisZ + offsetAZ;
        float nX = closestX - boxEdgeCenterX;
        float nY = closestY - boxEdgeCenterY;
        float nZ = closestZ - tb;
        float squaredLength = nX * nX + nY * nY + nZ * nZ;
        float fallbackSquaredLength = capsuleAxisY * capsuleAxisY + capsuleAxisX * capsuleAxisX;
        final float epsilon = 1e-10f;
        boolean useFallback = squaredLength < epsilon;
        boolean useSecondFallback = useFallback && fallbackSquaredLength < epsilon;
        if (useSecondFallback) {
            squaredLength = 1;
            nX = 1;
            nY = 0;
            nZ = 0;
        } else if (useFallback) {
            squaredLength = fallbackSquaredLength;
            nX = -capsuleAxisY;
            nY = capsuleAxisX;
            nZ = 0;
        }
        float calibrationDot = nX * offsetAX + nY * offsetAY + nZ * offsetAZ;
        if (calibrationDot < 0) {
            nX = -nX;
            nY = -nY;
            nZ = -nZ;
        }
        float inverseLength = 1f / (float) Math.sqrt(squaredLength);
        nX *= inverseLength;
        nY *= inverseLength;
        nZ *= inverseLength;
        // Refine.
        float boxExtreme = Math.abs(nX) * boxHalfWidth + Math.abs(nY) * boxHalfHeight + Math.abs(nZ) * boxHalfLength;
        float capsuleExtreme = nX * closestX + nY * closestY + nZ * closestZ;
        edgeDepth = boxExtreme - capsuleExtreme;
        edgeTa = ta;
        edgeNX = nX;
        edgeNY = nY;
        edgeNZ = nZ;
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Capsule a = (Capsule) shapeA;
        Box b = (Box) shapeB;
        // Prepare
        Quaternion.conjugate(orientationB, toLocalB);
        Quaternion.transform(offsetB, toLocalB, localOffsetA).negate();
        Quaternion.concatenate(orientationA, toLocalB, boxLocalOrientationA);
        Quaternion.transformUnitY(boxLocalOrientationA, capsuleAxis);
        float dot = Vector3.dot(localOffsetA, capsuleAxis);
        float clampedDot = Math.min(a.halfLength, Math.max(-a.halfLength, dot));
        float otcX = localOffsetA.x - capsuleAxis.x * clampedDot;
        float otcY = localOffsetA.y - capsuleAxis.y * clampedDot;
        float otcZ = localOffsetA.z - capsuleAxis.z * clampedDot;
        float edgeCenterX = otcX < 0 ? -b.halfWidth : b.halfWidth;
        float edgeCenterY = otcY < 0 ? -b.halfHeight : b.halfHeight;
        float edgeCenterZ = otcZ < 0 ? -b.halfLength : b.halfLength;
        float ox = localOffsetA.x, oy = localOffsetA.y, oz = localOffsetA.z;
        float cx = capsuleAxis.x, cy = capsuleAxis.y, cz = capsuleAxis.z;

        // Edge along local X (swizzle y, z, x).
        testAndRefineBoxEdge(oy, oz, ox, cy, cz, cx, a.halfLength, edgeCenterY, edgeCenterZ, b.halfHeight, b.halfLength, b.halfWidth);
        float ta = edgeTa, depth = edgeDepth;
        float lnX = edgeNZ, lnY = edgeNX, lnZ = edgeNY;
        // Edge along local Y (swizzle z, x, y).
        testAndRefineBoxEdge(oz, ox, oy, cz, cx, cy, a.halfLength, edgeCenterZ, edgeCenterX, b.halfLength, b.halfWidth, b.halfHeight);
        if (edgeDepth < depth) {
            ta = edgeTa;
            depth = edgeDepth;
            lnX = edgeNY;
            lnY = edgeNZ;
            lnZ = edgeNX;
        }
        // Edge along local Z.
        testAndRefineBoxEdge(ox, oy, oz, cx, cy, cz, a.halfLength, edgeCenterX, edgeCenterY, b.halfWidth, b.halfHeight, b.halfLength);
        if (edgeDepth < depth) {
            ta = edgeTa;
            depth = edgeDepth;
            lnX = edgeNX;
            lnY = edgeNY;
            lnZ = edgeNZ;
        }
        // Faces.
        float fxn = ox > 0 ? 1f : -1f;
        float fxDepth = b.halfWidth + Math.abs(cx) * a.halfLength - fxn * ox;
        if (fxDepth < depth) {
            depth = fxDepth;
            lnX = fxn;
            lnY = 0;
            lnZ = 0;
        }
        float fyn = oy > 0 ? 1f : -1f;
        float fyDepth = b.halfHeight + Math.abs(cy) * a.halfLength - fyn * oy;
        if (fyDepth < depth) {
            depth = fyDepth;
            lnX = 0;
            lnY = fyn;
            lnZ = 0;
        }
        float fzn = oz > 0 ? 1f : -1f;
        float fzDepth = b.halfLength + Math.abs(cz) * a.halfLength - fzn * oz;
        if (fzDepth < depth) {
            depth = fzDepth;
            lnX = 0;
            lnY = 0;
            lnZ = fzn;
        }

        // Pick the representative box face and clip the capsule axis against it.
        float xDot = lnX * fxn;
        float yDot = lnY * fyn;
        float zDot = lnZ * fzn;
        boolean useX = xDot > Math.max(yDot, zDot);
        boolean useY = !useX && yDot > zDot;
        boolean useZ = !useX && !useY;
        float faceNormalDotLocalNormal = useX ? xDot : useY ? yDot : zDot;
        float inverseFaceNormalDotLocalNormal = 1f / Math.max(1e-15f, faceNormalDotLocalNormal);
        float capsuleAxisDotFaceNormal = useX ? cx * fxn : useY ? cy * fyn : cz * fzn;
        float capsuleCenterDotFaceNormal = useX ? ox * fxn : useY ? oy * fyn : oz * fzn;
        float facePlaneOffset = useX ? b.halfWidth : useY ? b.halfHeight : b.halfLength;
        float tAxis = capsuleAxisDotFaceNormal * inverseFaceNormalDotLocalNormal;
        float tCenter = (capsuleCenterDotFaceNormal - facePlaneOffset) * inverseFaceNormalDotLocalNormal;
        float uaX = cx - lnX * tAxis, uaY = cy - lnY * tAxis, uaZ = cz - lnZ * tAxis;
        float ucX = ox - lnX * tCenter, ucY = oy - lnY * tCenter, ucZ = oz - lnZ * tCenter;
        float tangentSpaceAxisX = useX ? uaY : uaX;
        float tangentSpaceAxisY = useZ ? uaY : uaZ;
        float tangentSpaceCenterX = useX ? ucY : ucX;
        float tangentSpaceCenterY = useZ ? ucY : ucZ;

        float epsilonScale = Math.min(Math.max(b.halfWidth, Math.max(b.halfHeight, b.halfLength)), Math.max(a.halfLength, a.radius));
        float epsilon = epsilonScale * 1e-3f;
        float halfExtentX = epsilon + (useX ? b.halfHeight : b.halfWidth);
        float halfExtentY = epsilon + (useZ ? b.halfHeight : b.halfLength);
        float inverseAxisX = -1f / tangentSpaceAxisX;
        float inverseAxisY = -1f / tangentSpaceAxisY;
        float tX0 = (tangentSpaceCenterX - halfExtentX) * inverseAxisX;
        float tX1 = (tangentSpaceCenterX + halfExtentX) * inverseAxisX;
        float tY0 = (tangentSpaceCenterY - halfExtentY) * inverseAxisY;
        float tY1 = (tangentSpaceCenterY + halfExtentY) * inverseAxisY;
        float minX = Math.min(tX0, tX1);
        float maxX = Math.max(tX0, tX1);
        float minY = Math.min(tY0, tY1);
        float maxY = Math.max(tY0, tY1);
        if (Math.abs(tangentSpaceAxisX) < 1e-15f) {
            boolean contained = Math.abs(tangentSpaceCenterX) <= halfExtentX;
            minX = contained ? -Float.MAX_VALUE : Float.MAX_VALUE;
            maxX = contained ? Float.MAX_VALUE : -Float.MAX_VALUE;
        }
        if (Math.abs(tangentSpaceAxisY) < 1e-15f) {
            boolean contained = Math.abs(tangentSpaceCenterY) <= halfExtentY;
            minY = contained ? -Float.MAX_VALUE : Float.MAX_VALUE;
            maxY = contained ? Float.MAX_VALUE : -Float.MAX_VALUE;
        }
        float faceMin = Math.max(minX, minY);
        float faceMax = Math.min(maxX, maxY);
        float tMin = Math.max(Math.min(faceMin, a.halfLength), -a.halfLength);
        float tMax = Math.max(Math.min(faceMax, a.halfLength), -a.halfLength);
        if (faceMax >= faceMin) {
            tMin = Math.min(tMin, ta);
            tMax = Math.max(tMax, ta);
        } else {
            tMin = ta;
            tMax = ta;
        }
        float separationMin = tCenter + tAxis * tMin;
        float separationMax = tCenter + tAxis * tMax;
        float depth0 = a.radius - separationMin;
        float depth1 = a.radius - separationMax;

        Matrix3x3.createFromQuaternion(orientationB, orientationMatrixB);
        localNormal.set(lnX, lnY, lnZ);
        Matrix3x3.transform(localNormal, orientationMatrixB, manifold.normal);
        Vector3 normal = manifold.normal;
        manifold.count = 0;
        float minimumAcceptedDepth = -speculativeMargin;
        if (depth0 >= minimumAcceptedDepth) {
            scratch.scale(capsuleAxis, tMin);
            Matrix3x3.transform(scratch, orientationMatrixB, scratch);
            scratch.addScaled(normal, depth0 * 0.5f - a.radius);
            manifold.add(scratch, depth0, 0);
        }
        if (depth1 >= minimumAcceptedDepth && tMax - tMin > 1e-7f * a.halfLength) {
            scratch.scale(capsuleAxis, tMax);
            Matrix3x3.transform(scratch, orientationMatrixB, scratch);
            scratch.addScaled(normal, depth1 * 0.5f - a.radius);
            manifold.add(scratch, depth1, 1);
        }
    }
}
