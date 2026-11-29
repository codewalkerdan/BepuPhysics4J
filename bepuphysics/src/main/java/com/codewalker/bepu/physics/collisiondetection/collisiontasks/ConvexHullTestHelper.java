package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of ConvexHullTestHelper plus the setup shared by every "shape vs hull" tester: all of them work in the hull's
 * (B's) local space.
 */
final class ConvexHullTestHelper {
    final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3();
    /** A's orientation in B's local space. */
    final Matrix3x3 rA = new Matrix3x3();
    final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), initialNormal = new Vector3();

    void setup(Vector3 offsetB, Quaternion orientationA, Quaternion orientationB) {
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRA, worldRB, rA);
        Matrix3x3.transformTranspose(offsetB, worldRB, localOffsetB);
        localOffsetA.set(localOffsetB).negate();
        float centerDistance = localOffsetA.length();
        if (centerDistance < 1e-8f)
            initialNormal.set(0, 1, 0);
        else
            initialNormal.scale(localOffsetA, 1f / centerDistance);
    }

    /**
     * Picks the hull face that best represents the contact: the face whose plane passes closest to the closest point on
     * the hull, preferring (within the epsilon) the face most aligned with the normal. Returns the face index.
     */
    static int pickRepresentativeFace(ConvexHull hull, Vector3 localNormal, Vector3 closestOnHull, float boundingPlaneEpsilon) {
        Vector3[] normals = hull.boundingPlaneNormals;
        float bestFaceDot = Vector3.dot(normals[0], localNormal);
        float bestPlaneError = Math.abs(Vector3.dot(normals[0], closestOnHull) - hull.boundingPlaneOffsets[0]);
        int bestIndex = 0;
        for (int i = 1; i < normals.length; ++i) {
            float dot = Vector3.dot(normals[i], localNormal);
            float candidateError = Math.abs(Vector3.dot(normals[i], closestOnHull) - hull.boundingPlaneOffsets[i]);
            float errorImprovement = bestPlaneError - candidateError;
            if (errorImprovement >= boundingPlaneEpsilon || (errorImprovement > -boundingPlaneEpsilon && dot > bestFaceDot)) {
                bestFaceDot = dot;
                bestPlaneError = candidateError;
                bestIndex = i;
            }
        }
        return bestIndex;
    }
}
