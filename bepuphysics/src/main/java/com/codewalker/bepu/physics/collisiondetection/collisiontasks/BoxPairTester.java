package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Scalar port of BoxPairTester: SAT over 15 axes, then face clipping with candidate reduction to 4 contacts. */
public final class BoxPairTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new BoxPairTester();
    }

    private final Matrix3x3 worldRA = new Matrix3x3();
    private final Matrix3x3 worldRB = new Matrix3x3();
    private final Matrix3x3 rB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Vector3 bLocalOffsetB = new Vector3();
    private final Vector3 localNormal = new Vector3();
    private final Vector3 normalA = new Vector3();
    private final Vector3 tangentAX = new Vector3();
    private final Vector3 tangentAY = new Vector3();
    private final Vector3 normalB = new Vector3();
    private final Vector3 tangentBX = new Vector3();
    private final Vector3 tangentBY = new Vector3();
    private final Vector3 faceCenterA = new Vector3();
    private final Vector3 faceCenterB = new Vector3();
    private final Vector3 faceCenterBToFaceCenterA = new Vector3();
    private final Vector3 edgeOffsetAX = new Vector3();
    private final Vector3 edgeOffsetAY = new Vector3();
    private final Vector3 vertexA0 = new Vector3();
    private final Vector3 vertexA1 = new Vector3();
    private final Vector3 vertexA00 = new Vector3();
    private final Vector3 vertexA01 = new Vector3();
    private final Vector3 vertexA10 = new Vector3();
    private final Vector3 vertexA11 = new Vector3();
    private final Vector3 edgePlaneNormalAX = new Vector3();
    private final Vector3 edgePlaneNormalAY = new Vector3();
    private final Vector3 edgeOffsetBX = new Vector3();
    private final Vector3 edgeOffsetBY = new Vector3();
    private final Vector3 edgeStart0 = new Vector3();
    private final Vector3 edgeStart1 = new Vector3();
    private final Vector3 s0a00 = new Vector3();
    private final Vector3 s0a11 = new Vector3();
    private final Vector3 s1a00 = new Vector3();
    private final Vector3 s1a11 = new Vector3();
    private final Vector3 scratch = new Vector3();
    private final ManifoldCandidates candidates = new ManifoldCandidates(8);

    private float edgeDepth, edgeNX, edgeNY, edgeNZ;

    private void testEdgeEdge(float halfWidthA, float halfHeightA, float halfLengthA,
                              float halfWidthB, float halfHeightB, float halfLengthB,
                              float offsetBX, float offsetBY, float offsetBZ,
                              Vector3 rBX, Vector3 rBY, Vector3 rBZ, Vector3 edgeBDirection) {
        float x2 = edgeBDirection.x * edgeBDirection.x;
        float y2 = edgeBDirection.y * edgeBDirection.y;
        float z2 = edgeBDirection.z * edgeBDirection.z;
        float depth, lnX, lnY, lnZ;
        {
            // A's X edge x B's edge.
            float length = (float) Math.sqrt(y2 + z2);
            float inverseLength = 1f / length;
            lnX = 0;
            lnY = edgeBDirection.z * inverseLength;
            lnZ = -edgeBDirection.y * inverseLength;
            float extremeA = Math.abs(lnY) * halfHeightA + Math.abs(lnZ) * halfLengthA;
            float nBX = lnY * rBX.y + lnZ * rBX.z;
            float nBY = lnY * rBY.y + lnZ * rBY.z;
            float nBZ = lnY * rBZ.y + lnZ * rBZ.z;
            float extremeB = Math.abs(nBX) * halfWidthB + Math.abs(nBY) * halfHeightB + Math.abs(nBZ) * halfLengthB;
            depth = extremeA + extremeB - Math.abs(offsetBY * lnY + offsetBZ * lnZ);
            if (length < 1e-7f)
                depth = Float.MAX_VALUE;
        }
        {
            // A's Y edge x B's edge.
            float length = (float) Math.sqrt(x2 + z2);
            float inverseLength = 1f / length;
            float nX = edgeBDirection.z * inverseLength;
            float nZ = -edgeBDirection.x * inverseLength;
            float extremeA = Math.abs(nX) * halfWidthA + Math.abs(nZ) * halfLengthA;
            float nBX = nX * rBX.x + nZ * rBX.z;
            float nBY = nX * rBY.x + nZ * rBY.z;
            float nBZ = nX * rBZ.x + nZ * rBZ.z;
            float extremeB = Math.abs(nBX) * halfWidthB + Math.abs(nBY) * halfHeightB + Math.abs(nBZ) * halfLengthB;
            float d = extremeA + extremeB - Math.abs(offsetBX * nX + offsetBZ * nZ);
            if (length < 1e-7f)
                d = Float.MAX_VALUE;
            if (d < depth) {
                depth = d;
                lnX = nX;
                lnY = 0;
                lnZ = nZ;
            }
        }
        {
            // A's Z edge x B's edge.
            float length = (float) Math.sqrt(x2 + y2);
            float inverseLength = 1f / length;
            float nX = edgeBDirection.y * inverseLength;
            float nY = -edgeBDirection.x * inverseLength;
            float extremeA = Math.abs(nX) * halfWidthA + Math.abs(nY) * halfHeightA;
            float nBX = nX * rBX.x + nY * rBX.y;
            float nBY = nX * rBY.x + nY * rBY.y;
            float nBZ = nX * rBZ.x + nY * rBZ.y;
            float extremeB = Math.abs(nBX) * halfWidthB + Math.abs(nBY) * halfHeightB + Math.abs(nBZ) * halfLengthB;
            float d = extremeA + extremeB - Math.abs(offsetBX * nX + offsetBY * nY);
            if (length < 1e-7f)
                d = Float.MAX_VALUE;
            if (d < depth) {
                depth = d;
                lnX = nX;
                lnY = nY;
                lnZ = 0;
            }
        }
        edgeDepth = depth;
        edgeNX = lnX;
        edgeNY = lnY;
        edgeNZ = lnZ;
    }

    private float bestDepth;

    private void select(float candidateDepth, float nx, float ny, float nz) {
        if (candidateDepth < bestDepth) {
            bestDepth = candidateDepth;
            localNormal.set(nx, ny, nz);
        }
    }

    private void addBoxAVertex(Vector3 vertex, int featureId, Vector3 faceNormalB, Vector3 contactNormal, float inverseContactNormalDotFaceNormalB,
                               float halfSpanBX, float halfSpanBY) {
        float planeDistance = (vertex.x - faceCenterB.x) * faceNormalB.x + (vertex.y - faceCenterB.y) * faceNormalB.y + (vertex.z - faceCenterB.z) * faceNormalB.z;
        float s = planeDistance * inverseContactNormalDotFaceNormalB;
        // vertexOffsetOnBFace = vertex - contactNormal * s - faceCenterB
        float vx = vertex.x - contactNormal.x * s - faceCenterB.x;
        float vy = vertex.y - contactNormal.y * s - faceCenterB.y;
        float vz = vertex.z - contactNormal.z * s - faceCenterB.z;
        float cx = vx * tangentBX.x + vy * tangentBX.y + vz * tangentBX.z;
        float cy = vx * tangentBY.x + vy * tangentBY.y + vz * tangentBY.z;
        boolean contained = Math.abs(cx) <= halfSpanBX && Math.abs(cy) <= halfSpanBY;
        if (contained && candidates.count < 8)
            candidates.add(cx, cy, featureId);
    }

    // Outputs of clipBoxBEdgesAgainstBoxAFace.
    private float clipMin0, clipMax0, clipMin1, clipMax1;
    private float edgeMin0, edgeMax0, edgeMin1, edgeMax1;

    private void clipBoxBEdgeAgainstBoxAFace(Vector3 edgeDirection, Vector3 b0a00, Vector3 b0a11, Vector3 b1a00, Vector3 b1a11, Vector3 boxEdgePlaneNormal) {
        float distance00 = Vector3.dot(b0a00, boxEdgePlaneNormal);
        float distance01 = Vector3.dot(b0a11, boxEdgePlaneNormal);
        float distance10 = Vector3.dot(b1a00, boxEdgePlaneNormal);
        float distance11 = Vector3.dot(b1a11, boxEdgePlaneNormal);
        float velocity = Vector3.dot(boxEdgePlaneNormal, edgeDirection);
        float inverseVelocity = 1f / velocity;
        boolean edgeStartIsInside0 = distance00 * distance01 <= 0;
        boolean edgeStartIsInside1 = distance10 * distance11 <= 0;
        boolean dontUseFallback = Math.abs(velocity) > 1e-15f;
        float t00 = distance00 * inverseVelocity;
        float t01 = distance01 * inverseVelocity;
        float t10 = distance10 * inverseVelocity;
        float t11 = distance11 * inverseVelocity;
        if (dontUseFallback) {
            edgeMin0 = Math.min(t00, t01);
            edgeMax0 = Math.max(t00, t01);
            edgeMin1 = Math.min(t10, t11);
            edgeMax1 = Math.max(t10, t11);
        } else {
            edgeMin0 = edgeStartIsInside0 ? -Float.MAX_VALUE : Float.MAX_VALUE;
            edgeMax0 = edgeStartIsInside0 ? Float.MAX_VALUE : -Float.MAX_VALUE;
            edgeMin1 = edgeStartIsInside1 ? -Float.MAX_VALUE : Float.MAX_VALUE;
            edgeMax1 = edgeStartIsInside1 ? Float.MAX_VALUE : -Float.MAX_VALUE;
        }
    }

    private void clipBoxBEdgesAgainstBoxAFace(Vector3 edgeStartB0, Vector3 edgeStartB1, Vector3 edgeDirectionB, float halfSpanB) {
        s0a00.sub(vertexA00, edgeStartB0);
        s0a11.sub(vertexA11, edgeStartB0);
        s1a00.sub(vertexA00, edgeStartB1);
        s1a11.sub(vertexA11, edgeStartB1);
        clipBoxBEdgeAgainstBoxAFace(edgeDirectionB, s0a00, s0a11, s1a00, s1a11, edgePlaneNormalAX);
        float minX0 = edgeMin0, maxX0 = edgeMax0, minX1 = edgeMin1, maxX1 = edgeMax1;
        clipBoxBEdgeAgainstBoxAFace(edgeDirectionB, s0a00, s0a11, s1a00, s1a11, edgePlaneNormalAY);
        float minY0 = edgeMin0, maxY0 = edgeMax0, minY1 = edgeMin1, maxY1 = edgeMax1;
        clipMin0 = Math.max(-halfSpanB, Math.max(minX0, minY0));
        clipMax0 = Math.min(halfSpanB, Math.min(maxX0, maxY0));
        clipMin1 = Math.max(-halfSpanB, Math.max(minX1, minY1));
        clipMax1 = Math.min(halfSpanB, Math.min(maxX1, maxY1));
    }

    private void addContactsForEdge(float min, float minX, float minY, int minId, float max, float maxX, float maxY, int maxId, float halfSpanB, float epsilon) {
        if (max - min > epsilon && Math.abs(min) < halfSpanB)
            candidates.add(minX, minY, minId);
        if (max >= min && Math.abs(max) <= halfSpanB)
            candidates.add(maxX, maxY, maxId);
    }

    private void createEdgeContacts(float halfSpanBX, float halfSpanBY, Vector3 contactNormal,
                                    int featureIdX0, int featureIdX1, int featureIdY0, int featureIdY1, float epsilonScale) {
        edgePlaneNormalAX.cross(tangentAY, contactNormal);
        edgePlaneNormalAY.cross(tangentAX, contactNormal);
        edgeOffsetBX.scale(tangentBY, halfSpanBY);
        edgeOffsetBY.scale(tangentBX, halfSpanBX);
        edgeStart0.sub(faceCenterB, edgeOffsetBX);
        edgeStart1.add(faceCenterB, edgeOffsetBX);
        clipBoxBEdgesAgainstBoxAFace(edgeStart0, edgeStart1, tangentBX, halfSpanBX);
        float minX0 = clipMin0, maxX0 = clipMax0, unflippedMinX1 = clipMin1, unflippedMaxX1 = clipMax1;
        edgeStart0.sub(faceCenterB, edgeOffsetBY);
        edgeStart1.add(faceCenterB, edgeOffsetBY);
        clipBoxBEdgesAgainstBoxAFace(edgeStart0, edgeStart1, tangentBY, halfSpanBY);
        float unflippedMinY0 = clipMin0, unflippedMaxY0 = clipMax0, minY1 = clipMin1, maxY1 = clipMax1;
        float minX1 = -unflippedMaxX1;
        float maxX1 = -unflippedMinX1;
        float minY0 = -unflippedMaxY0;
        float maxY0 = -unflippedMinY0;
        final int edgeFeatureIdOffset = 64;
        float epsilon = epsilonScale * 1e-5f;
        addContactsForEdge(minX0, minX0, -halfSpanBY, featureIdX0, maxX0, maxX0, -halfSpanBY, featureIdX0 + edgeFeatureIdOffset, halfSpanBX, epsilon);
        addContactsForEdge(minY1, halfSpanBX, minY1, featureIdY1, maxY1, halfSpanBX, maxY1, featureIdY1 + edgeFeatureIdOffset, halfSpanBY, epsilon);
        addContactsForEdge(minX1, unflippedMaxX1, halfSpanBY, featureIdX1, maxX1, unflippedMinX1, halfSpanBY, featureIdX1 + edgeFeatureIdOffset, halfSpanBX, epsilon);
        addContactsForEdge(minY0, -halfSpanBX, unflippedMaxY0, featureIdY0, maxY0, -halfSpanBX, unflippedMinY0, featureIdY0 + edgeFeatureIdOffset, halfSpanBY, epsilon);
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Box a = (Box) shapeA;
        Box b = (Box) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRB, worldRA, rB);
        Matrix3x3.transformTranspose(offsetB, worldRA, localOffsetB);
        float ox = localOffsetB.x, oy = localOffsetB.y, oz = localOffsetB.z;

        testEdgeEdge(a.halfWidth, a.halfHeight, a.halfLength, b.halfWidth, b.halfHeight, b.halfLength, ox, oy, oz, rB.x, rB.y, rB.z, rB.x);
        bestDepth = edgeDepth;
        localNormal.set(edgeNX, edgeNY, edgeNZ);
        testEdgeEdge(a.halfWidth, a.halfHeight, a.halfLength, b.halfWidth, b.halfHeight, b.halfLength, ox, oy, oz, rB.x, rB.y, rB.z, rB.y);
        select(edgeDepth, edgeNX, edgeNY, edgeNZ);
        testEdgeEdge(a.halfWidth, a.halfHeight, a.halfLength, b.halfWidth, b.halfHeight, b.halfLength, ox, oy, oz, rB.x, rB.y, rB.z, rB.z);
        select(edgeDepth, edgeNX, edgeNY, edgeNZ);

        float absRBXx = Math.abs(rB.x.x), absRBXy = Math.abs(rB.x.y), absRBXz = Math.abs(rB.x.z);
        float absRBYx = Math.abs(rB.y.x), absRBYy = Math.abs(rB.y.y), absRBYz = Math.abs(rB.y.z);
        float absRBZx = Math.abs(rB.z.x), absRBZy = Math.abs(rB.z.y), absRBZz = Math.abs(rB.z.z);
        select(a.halfWidth + b.halfWidth * absRBXx + b.halfHeight * absRBYx + b.halfLength * absRBZx - Math.abs(ox), 1, 0, 0);
        select(a.halfHeight + b.halfWidth * absRBXy + b.halfHeight * absRBYy + b.halfLength * absRBZy - Math.abs(oy), 0, 1, 0);
        select(a.halfLength + b.halfWidth * absRBXz + b.halfHeight * absRBYz + b.halfLength * absRBZz - Math.abs(oz), 0, 0, 1);
        Matrix3x3.transformTranspose(localOffsetB, rB, bLocalOffsetB);
        select(b.halfWidth + a.halfWidth * absRBXx + a.halfHeight * absRBXy + a.halfLength * absRBXz - Math.abs(bLocalOffsetB.x), rB.x.x, rB.x.y, rB.x.z);
        select(b.halfHeight + a.halfWidth * absRBYx + a.halfHeight * absRBYy + a.halfLength * absRBYz - Math.abs(bLocalOffsetB.y), rB.y.x, rB.y.y, rB.y.z);
        select(b.halfLength + a.halfWidth * absRBZx + a.halfHeight * absRBZy + a.halfLength * absRBZz - Math.abs(bLocalOffsetB.z), rB.z.x, rB.z.y, rB.z.z);

        float minimumDepth = -speculativeMargin;
        if (!(bestDepth >= minimumDepth))
            return;

        // The normal must point from B to A.
        if (Vector3.dot(localNormal, localOffsetB) > 0)
            localNormal.negate();
        Vector3 normal = manifold.normal;
        Matrix3x3.transform(localNormal, worldRA, normal);

        // Representative face on A.
        float absAXDot = Math.abs(Vector3.dot(normal, worldRA.x));
        float absAYDot = Math.abs(Vector3.dot(normal, worldRA.y));
        float absAZDot = Math.abs(Vector3.dot(normal, worldRA.z));
        float maxADot = Math.max(absAXDot, Math.max(absAYDot, absAZDot));
        boolean useAX = maxADot == absAXDot;
        boolean useAY = !useAX && maxADot == absAYDot;
        normalA.set(useAX ? worldRA.x : useAY ? worldRA.y : worldRA.z);
        tangentAX.set(useAX ? worldRA.z : useAY ? worldRA.x : worldRA.y);
        tangentAY.set(useAX ? worldRA.y : useAY ? worldRA.z : worldRA.x);
        float halfSpanAX = useAX ? a.halfLength : useAY ? a.halfWidth : a.halfHeight;
        float halfSpanAY = useAX ? a.halfHeight : useAY ? a.halfLength : a.halfWidth;
        float halfSpanAZ = useAX ? a.halfWidth : useAY ? a.halfHeight : a.halfLength;
        final int localXId = 1, localYId = 4, localZId = 16;
        int axisIdAX = useAX ? localZId : useAY ? localXId : localYId;
        int axisIdAY = useAX ? localYId : useAY ? localZId : localXId;
        int axisIdAZ = useAX ? localXId : useAY ? localYId : localZId;

        // Representative face on B.
        float absBXDot = Math.abs(Vector3.dot(normal, worldRB.x));
        float absBYDot = Math.abs(Vector3.dot(normal, worldRB.y));
        float absBZDot = Math.abs(Vector3.dot(normal, worldRB.z));
        float maxBDot = Math.max(absBXDot, Math.max(absBYDot, absBZDot));
        boolean useBX = maxBDot == absBXDot;
        boolean useBY = !useBX && maxBDot == absBYDot;
        normalB.set(useBX ? worldRB.x : useBY ? worldRB.y : worldRB.z);
        tangentBX.set(useBX ? worldRB.z : useBY ? worldRB.x : worldRB.y);
        tangentBY.set(useBX ? worldRB.y : useBY ? worldRB.z : worldRB.x);
        float halfSpanBX = useBX ? b.halfLength : useBY ? b.halfWidth : b.halfHeight;
        float halfSpanBY = useBX ? b.halfHeight : useBY ? b.halfLength : b.halfWidth;
        float halfSpanBZ = useBX ? b.halfWidth : useBY ? b.halfHeight : b.halfLength;
        int axisIdBX = useBX ? localZId : useBY ? localXId : localYId;
        int axisIdBY = useBX ? localYId : useBY ? localZId : localXId;
        int axisIdBZ = useBX ? localXId : useBY ? localYId : localZId;

        float calibrationDotA = Vector3.dot(normalA, normal);
        if (calibrationDotA > 0)
            normalA.negate();
        float calibrationDotB = Vector3.dot(normalB, normal);
        if (calibrationDotB < 0)
            normalB.negate();

        faceCenterA.scale(normalA, halfSpanAZ);
        faceCenterB.scale(normalB, halfSpanBZ).add(offsetB);
        faceCenterBToFaceCenterA.sub(faceCenterA, faceCenterB);
        edgeOffsetAX.scale(tangentAY, halfSpanAY);
        edgeOffsetAY.scale(tangentAX, halfSpanAX);
        vertexA0.sub(faceCenterA, edgeOffsetAX);
        vertexA00.sub(vertexA0, edgeOffsetAY);
        vertexA1.add(faceCenterA, edgeOffsetAX);
        vertexA11.add(vertexA1, edgeOffsetAY);

        float epsilonScale = Math.min(Math.max(halfSpanAX, Math.max(halfSpanAY, halfSpanAZ)), Math.max(halfSpanBX, Math.max(halfSpanBY, halfSpanBZ)));

        int twiceAxisIdBX = axisIdBX * 2;
        int axisZEdgeIdContribution = axisIdBZ * 3;
        int edgeIdBX0 = twiceAxisIdBX + axisIdBY + axisZEdgeIdContribution;
        int edgeIdBX1 = twiceAxisIdBX + axisIdBY * 3 + axisZEdgeIdContribution;
        int twiceAxisIdBY = axisIdBY * 2;
        int edgeIdBY0 = axisIdBX + twiceAxisIdBY + axisZEdgeIdContribution;
        int edgeIdBY1 = axisIdBX * 3 + twiceAxisIdBY + axisZEdgeIdContribution;

        candidates.clear();
        createEdgeContacts(halfSpanBX, halfSpanBY, normal, edgeIdBX0, edgeIdBX1, edgeIdBY0, edgeIdBY1, epsilonScale);

        int vertexId00 = -axisIdAZ;
        vertexA01.add(vertexA0, edgeOffsetAY);
        int vertexId01 = -(axisIdAZ + axisIdAY);
        vertexA10.sub(vertexA1, edgeOffsetAY);
        int vertexId10 = -(axisIdAZ + axisIdAX);
        int vertexId11 = -(axisIdAZ + axisIdAX + axisIdAY);
        float normalDot = Vector3.dot(normalB, normal);
        float inverseContactNormalDotFaceNormalB = Math.abs(normalDot) > 1e-10f ? 1f / normalDot : Float.MAX_VALUE;
        addBoxAVertex(vertexA00, vertexId00, normalB, normal, inverseContactNormalDotFaceNormalB, halfSpanBX, halfSpanBY);
        addBoxAVertex(vertexA01, vertexId01, normalB, normal, inverseContactNormalDotFaceNormalB, halfSpanBX, halfSpanBY);
        addBoxAVertex(vertexA10, vertexId10, normalB, normal, inverseContactNormalDotFaceNormalB, halfSpanBX, halfSpanBY);
        addBoxAVertex(vertexA11, vertexId11, normalB, normal, inverseContactNormalDotFaceNormalB, halfSpanBX, halfSpanBY);

        candidates.computeDepths(normalA, -1f / Math.abs(calibrationDotA), faceCenterBToFaceCenterA, tangentBX, tangentBY);
        candidates.reduce(epsilonScale, minimumDepth);
        for (int i = 0; i < 4; ++i) {
            int c = candidates.reduced[i];
            if (c < 0)
                continue;
            scratch.scale(tangentBX, candidates.x[c]).addScaled(tangentBY, candidates.y[c]).add(faceCenterB);
            manifold.add(scratch, candidates.depth[c], candidates.featureId[c]);
        }
    }
}
