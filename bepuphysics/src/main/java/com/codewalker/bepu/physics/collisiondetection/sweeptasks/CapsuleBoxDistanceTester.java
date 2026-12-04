package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of bepu's {@code CapsuleBoxDistanceTester}: in the box's local space, the deepest of the capsule endpoint
 * normals, box edge versus capsule axis normals and the box vertex versus capsule axis normal gives the separation.
 */
public final class CapsuleBoxDistanceTester extends PairDistanceTester.PerLane {
    @Override
    public PairDistanceTester createWorkerCopy() {
        return new CapsuleBoxDistanceTester();
    }

    private final Matrix3x3 rB = new Matrix3x3();
    private final Vector3 capsuleAxis = new Vector3(), localCapsuleAxis = new Vector3(), localOffsetB = new Vector3(), localOffsetA = new Vector3();
    private final Vector3 endpoint0 = new Vector3(), endpoint1 = new Vector3();
    private final Vector3 localNormal = new Vector3(), localNormalCandidate = new Vector3(), localClosest = new Vector3(), localClosestCandidate = new Vector3();
    private final Vector3 edgeLocalNormal = new Vector3(), edgeLocalNormalCandidate = new Vector3(), edgeLocalClosest = new Vector3();
    private final float[] edgeResult = new float[4];

    /** TestBoxEdge with the edge along local z (callers swizzle): writes depth, nX, nY, nZ to edgeResult. */
    private void testBoxEdge(float offsetAX, float offsetAY, float offsetAZ, float capsuleAxisX, float capsuleAxisY, float capsuleAxisZ,
                             float boxHalfWidth, float boxHalfHeight, float boxHalfLength) {
        float length = (float) Math.sqrt(capsuleAxisX * capsuleAxisX + capsuleAxisY * capsuleAxisY);
        float inverseLength = 1f / length;
        boolean useFallbackNormal = length < 1e-7f;
        float nX = useFallbackNormal ? 1 : -capsuleAxisY * inverseLength;
        float nY = useFallbackNormal ? 0 : capsuleAxisX * inverseLength;
        float nZ = 0;
        // The normal is perpendicular to the capsule axis, so the capsule's extent along it is zero.
        edgeResult[0] = Math.abs(nX) * boxHalfWidth + Math.abs(nY) * boxHalfHeight + Math.abs(nZ) * boxHalfLength
                - Math.abs(offsetAX * nX + offsetAY * nY + offsetAZ * nZ);
        edgeResult[1] = nX;
        edgeResult[2] = nY;
        edgeResult[3] = nZ;
    }

    private static void getEdgeClosestPoint(Vector3 normal, int edgeDirectionIndex, Box box, Vector3 offsetA, Vector3 capsuleAxis, float capsuleHalfLength,
                                            Vector3 closestPointFromEdge) {
        float calibrationDot = normal.x * offsetA.x + normal.y * offsetA.y + normal.z * offsetA.z;
        if (calibrationDot < 0)
            normal.set(-normal.x, -normal.y, -normal.z);
        // May give a closest point in the middle of the box when the capsule is parallel to a face; that's fine.
        float centerX = normal.x == 0 ? 0 : normal.x > 0 ? box.halfWidth : -box.halfWidth;
        float centerY = normal.y == 0 ? 0 : normal.y > 0 ? box.halfHeight : -box.halfHeight;
        float centerZ = normal.z == 0 ? 0 : normal.z > 0 ? box.halfLength : -box.halfLength;
        float edgeX = edgeDirectionIndex == 0 ? 1 : 0, edgeY = edgeDirectionIndex == 1 ? 1 : 0, edgeZ = edgeDirectionIndex == 2 ? 1 : 0;
        // Closest approach along the capsule axis to the box edge's line (as in the capsule pair tester).
        float abX = centerX - offsetA.x, abY = centerY - offsetA.y, abZ = centerZ - offsetA.z;
        float abda = abX * capsuleAxis.x + abY * capsuleAxis.y + abZ * capsuleAxis.z;
        float abdb = abX * edgeX + abY * edgeY + abZ * edgeZ;
        float dadb = capsuleAxis.x * edgeX + capsuleAxis.y * edgeY + capsuleAxis.z * edgeZ;
        float ta = (abda - abdb * dadb) / Math.max(1e-15f, 1f - dadb * dadb);
        // Constrain ta to the projection of the box edge onto the capsule axis.
        float bHalfExtent = edgeDirectionIndex == 0 ? box.halfWidth : edgeDirectionIndex == 1 ? box.halfHeight : box.halfLength;
        float bOntoAOffset = bHalfExtent * Math.abs(dadb);
        float taMin = Math.max(-capsuleHalfLength, Math.min(capsuleHalfLength, abda - bOntoAOffset));
        float taMax = Math.min(capsuleHalfLength, Math.max(-capsuleHalfLength, abda + bOntoAOffset));
        ta = Math.min(Math.max(ta, taMin), taMax);
        closestPointFromEdge.set(offsetA.x + capsuleAxis.x * ta, offsetA.y + capsuleAxis.y * ta, offsetA.z + capsuleAxis.z * ta);
    }

    /** Returns the depth along the endpoint's normal (float.MaxValue if the endpoint is inside the box) and writes the normal. */
    private static float testEndpointNormal(Vector3 offsetA, Vector3 capsuleAxis, float capsuleHalfLength, Vector3 endpoint, Box box, Vector3 normal) {
        float clampedX = Math.min(box.halfWidth, Math.max(-box.halfWidth, endpoint.x));
        float clampedY = Math.min(box.halfHeight, Math.max(-box.halfHeight, endpoint.y));
        float clampedZ = Math.min(box.halfLength, Math.max(-box.halfLength, endpoint.z));
        normal.set(endpoint.x - clampedX, endpoint.y - clampedY, endpoint.z - clampedZ);
        float length = (float) Math.sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
        float inverseLength = 1f / length;
        normal.set(normal.x * inverseLength, normal.y * inverseLength, normal.z * inverseLength);
        // depth = box extent + capsule extent along the normal - separation along the normal.
        float baN = offsetA.x * normal.x + offsetA.y * normal.y + offsetA.z * normal.z;
        float daN = capsuleAxis.x * normal.x + capsuleAxis.y * normal.y + capsuleAxis.z * normal.z;
        float depth = Math.abs(normal.x) * box.halfWidth + Math.abs(normal.y) * box.halfHeight + Math.abs(normal.z) * box.halfLength
                + Math.abs(daN * capsuleHalfLength) - Math.abs(baN);
        return length > 1e-10f ? depth : Float.MAX_VALUE;
    }

    /** The box vertex versus capsule axis case, which the endpoint and edge cases don't cover. Returns the depth. */
    private static float testVertexAxis(Box box, Vector3 offsetA, Vector3 capsuleAxis, float capsuleHalfLength, Vector3 normal, Vector3 closestA) {
        float dot = offsetA.x * capsuleAxis.x + offsetA.y * capsuleAxis.y + offsetA.z * capsuleAxis.z;
        float clampedDot = Math.min(capsuleHalfLength, Math.max(-capsuleHalfLength, dot));
        float closestOnAxisX = offsetA.x - capsuleAxis.x * clampedDot;
        float closestOnAxisY = offsetA.y - capsuleAxis.y * clampedDot;
        float closestOnAxisZ = offsetA.z - capsuleAxis.z * clampedDot;
        float vertexX = closestOnAxisX < 0 ? -box.halfWidth : box.halfWidth;
        float vertexY = closestOnAxisY < 0 ? -box.halfHeight : box.halfHeight;
        float vertexZ = closestOnAxisZ < 0 ? -box.halfLength : box.halfLength;
        float toVertexX = vertexX - offsetA.x, toVertexY = vertexY - offsetA.y, toVertexZ = vertexZ - offsetA.z;
        float vertexDot = toVertexX * capsuleAxis.x + toVertexY * capsuleAxis.y + toVertexZ * capsuleAxis.z;
        closestA.set(capsuleAxis.x * vertexDot + offsetA.x, capsuleAxis.y * vertexDot + offsetA.y, capsuleAxis.z * vertexDot + offsetA.z);
        float vx = closestA.x - vertexX, vy = closestA.y - vertexY, vz = closestA.z - vertexZ;
        float length = (float) Math.sqrt(vx * vx + vy * vy + vz * vz);
        float inverseLength = 1f / length;
        normal.set(vx * inverseLength, vy * inverseLength, vz * inverseLength);
        // Perpendicular to the capsule axis by construction, so no capsule extent.
        float depth = Math.abs(normal.x) * box.halfWidth + Math.abs(normal.y) * box.halfHeight + Math.abs(normal.z) * box.halfLength
                - Math.abs(offsetA.x * normal.x + offsetA.y * normal.y + offsetA.z * normal.z);
        return length < 1e-10f ? Float.MAX_VALUE : depth;
    }

    @Override
    protected void testLane(IConvexShape shapeA, IConvexShape shapeB, DistanceLanes lanes, int i) {
        Capsule a = (Capsule) shapeA;
        Box b = (Box) shapeB;
        // Bring the capsule into the box's local space.
        Matrix3x3.createFromQuaternion(lanes.orientationB[i], rB);
        Quaternion.transformUnitY(lanes.orientationA[i], capsuleAxis);
        Matrix3x3.transformTranspose(capsuleAxis, rB, localCapsuleAxis);
        Matrix3x3.transformTranspose(lanes.offsetB[i], rB, localOffsetB);
        localOffsetA.negate(localOffsetB);
        float ex = localCapsuleAxis.x * a.halfLength, ey = localCapsuleAxis.y * a.halfLength, ez = localCapsuleAxis.z * a.halfLength;
        endpoint0.set(localOffsetA.x - ex, localOffsetA.y - ey, localOffsetA.z - ez);
        float depth = testEndpointNormal(localOffsetA, localCapsuleAxis, a.halfLength, endpoint0, b, localNormal);
        endpoint1.set(localOffsetA.x + ex, localOffsetA.y + ey, localOffsetA.z + ez);
        float depthCandidate = testEndpointNormal(localOffsetA, localCapsuleAxis, a.halfLength, endpoint1, b, localNormalCandidate);
        if (depthCandidate < depth)
            localNormal.set(localNormalCandidate);
        depth = Math.min(depth, depthCandidate);
        // The endpoint choice is deferred until the normal is known.
        float endpointChoiceDot = localCapsuleAxis.x * localNormal.x + localCapsuleAxis.y * localNormal.y + localCapsuleAxis.z * localNormal.z;
        localClosest.set(endpointChoiceDot < 0 ? endpoint1 : endpoint0);

        // Box edges against the capsule axis; swizzle XYZ -> YZX, then ZXY, then XYZ.
        testBoxEdge(localOffsetA.y, localOffsetA.z, localOffsetA.x, localCapsuleAxis.y, localCapsuleAxis.z, localCapsuleAxis.x, b.halfHeight, b.halfLength, b.halfWidth);
        float edgeDepth = edgeResult[0];
        edgeLocalNormal.set(edgeResult[3], edgeResult[1], edgeResult[2]);
        int edgeDirectionIndex = 0;
        testBoxEdge(localOffsetA.z, localOffsetA.x, localOffsetA.y, localCapsuleAxis.z, localCapsuleAxis.x, localCapsuleAxis.y, b.halfLength, b.halfWidth, b.halfHeight);
        float edgeDepthCandidate = edgeResult[0];
        edgeLocalNormalCandidate.set(edgeResult[2], edgeResult[3], edgeResult[1]);
        if (edgeDepthCandidate < edgeDepth) {
            edgeLocalNormal.set(edgeLocalNormalCandidate);
            edgeDirectionIndex = 1;
        }
        edgeDepth = Math.min(edgeDepth, edgeDepthCandidate);
        testBoxEdge(localOffsetA.x, localOffsetA.y, localOffsetA.z, localCapsuleAxis.x, localCapsuleAxis.y, localCapsuleAxis.z, b.halfWidth, b.halfHeight, b.halfLength);
        edgeDepthCandidate = edgeResult[0];
        edgeLocalNormalCandidate.set(edgeResult[1], edgeResult[2], edgeResult[3]);
        if (edgeDepthCandidate < edgeDepth) {
            edgeLocalNormal.set(edgeLocalNormalCandidate);
            edgeDirectionIndex = 2;
        }
        edgeDepth = Math.min(edgeDepth, edgeDepthCandidate);
        if (edgeDepth < depth) {
            getEdgeClosestPoint(edgeLocalNormal, edgeDirectionIndex, b, localOffsetA, localCapsuleAxis, a.halfLength, edgeLocalClosest);
            localNormal.set(edgeLocalNormal);
            localClosest.set(edgeLocalClosest);
            depth = edgeDepth;
        }
        depthCandidate = testVertexAxis(b, localOffsetA, localCapsuleAxis, a.halfLength, localNormalCandidate, localClosestCandidate);
        if (depthCandidate < depth) {
            localNormal.set(localNormalCandidate);
            localClosest.set(localClosestCandidate);
        }
        depth = Math.min(depth, depthCandidate);
        // Back to world space.
        Vector3 normal = Matrix3x3.transform(localNormal, rB, lanes.normal[i]);
        Vector3 closestA = Matrix3x3.transform(localClosest, rB, lanes.closestA[i]);
        Vector3 offsetB = lanes.offsetB[i];
        closestA.set(closestA.x + offsetB.x - normal.x * a.radius, closestA.y + offsetB.y - normal.y * a.radius, closestA.z + offsetB.z - normal.z * a.radius);
        float distance = -depth - a.radius;
        lanes.distance[i] = distance;
        lanes.intersected[i] = distance < 0;
    }
}
