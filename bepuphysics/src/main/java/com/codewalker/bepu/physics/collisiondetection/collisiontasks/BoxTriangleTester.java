package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.MeshReduction;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of BoxTriangleTester. Separating axis test in the box's local space over the 9 edge-edge axes, the 3 box face
 * normals and the triangle normal; contacts come from box face vertices projected onto the triangle and triangle edges
 * clipped against the box face (on the contact plane), reduced to four.
 */
public final class BoxTriangleTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new BoxTriangleTester();
    }

    private final Matrix3x3 worldRA = new Matrix3x3(), worldRB = new Matrix3x3(), rB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Vector3 vA = new Vector3(), vB = new Vector3(), vC = new Vector3(), localTriangleCenter = new Vector3();
    private final Vector3 ab = new Vector3(), bc = new Vector3(), ca = new Vector3();
    private final Vector3 localNormal = new Vector3(), candidateNormal = new Vector3();
    private final Vector3 triangleNormal = new Vector3();
    private final Vector3 boxTangentX = new Vector3(), boxTangentY = new Vector3(), boxFaceNormal = new Vector3(), boxFaceCenter = new Vector3();
    private final Vector3 triangleTangentX = new Vector3(), triangleTangentY = new Vector3();
    private final Vector3 boxEdgeOffsetX = new Vector3(), boxEdgeOffsetY = new Vector3();
    private final Vector3 v00 = new Vector3(), v01 = new Vector3(), v10 = new Vector3(), v11 = new Vector3();
    private final Vector3 abEdgePlaneNormal = new Vector3(), bcEdgePlaneNormal = new Vector3(), caEdgePlaneNormal = new Vector3();
    private final Vector3 edgePlaneNormalX = new Vector3(), edgePlaneNormalY = new Vector3();
    private final Vector3 faceCenterBToFaceCenterA = new Vector3();
    private final Vector3 s0 = new Vector3(), s1 = new Vector3(), s2 = new Vector3();
    private final ManifoldCandidates candidates = new ManifoldCandidates(10);
    private float depth;

    private static float depthForInterval(float boxExtreme, float a, float b, float c) {
        float minB = Math.min(a, Math.min(b, c));
        float maxB = Math.max(a, Math.max(b, c));
        return Math.min(boxExtreme - minB, maxB + boxExtreme);
    }

    /**
     * Port of TestBoxEdgeAgainstTriangleEdge, written for the box X edge (the caller swizzles): the normal is
     * (0, offsetZ, -offsetY) normalized and calibrated to point from the triangle to the box. Returns the depth;
     * the normal's two nonzero components go to {@code normalYZ}.
     */
    private static float testBoxEdgeAgainstTriangleEdge(float triangleEdgeOffsetY, float triangleEdgeOffsetZ, float triangleCenterY, float triangleCenterZ,
                                                        float edgeOffsetYSquared, float edgeOffsetZSquared, float halfHeight, float halfLength,
                                                        float vAY, float vAZ, float vBY, float vBZ, float vCY, float vCZ, float[] normalYZ) {
        float localNormalY = triangleEdgeOffsetZ;
        float localNormalZ = -triangleEdgeOffsetY;
        float calibrationDot = triangleCenterY * localNormalY + triangleCenterZ * localNormalZ;
        float length = (float) Math.sqrt(edgeOffsetYSquared + edgeOffsetZSquared);
        float inverseLength = (calibrationDot < 0 ? 1f : -1f) / length;
        localNormalY *= inverseLength;
        localNormalZ *= inverseLength;
        float extremeA = Math.abs(localNormalY) * halfHeight + Math.abs(localNormalZ) * halfLength;
        float nVA = vAY * localNormalY + vAZ * localNormalZ;
        float nVB = vBY * localNormalY + vBZ * localNormalZ;
        float nVC = vCY * localNormalY + vCZ * localNormalZ;
        normalYZ[0] = localNormalY;
        normalYZ[1] = localNormalZ;
        float depth = depthForInterval(extremeA, nVA, nVB, nVC);
        return length < 1e-7f ? Float.MAX_VALUE : depth;
    }

    private final float[] normalYZ = new float[2];

    /** Port of TestBoxEdgesAgainstTriangleEdge; returns the depth and writes the best normal. */
    private float testBoxEdgesAgainstTriangleEdge(Box a, Vector3 e, Vector3 center, Vector3 normal) {
        float x2 = e.x * e.x, y2 = e.y * e.y, z2 = e.z * e.z;
        // A.X x edge
        float depth = testBoxEdgeAgainstTriangleEdge(e.y, e.z, center.y, center.z, y2, z2, a.halfHeight, a.halfLength,
                vA.y, vA.z, vB.y, vB.z, vC.y, vC.z, normalYZ);
        normal.set(0, normalYZ[0], normalYZ[1]);
        // A.Y x edge
        float candidate = testBoxEdgeAgainstTriangleEdge(e.x, e.z, center.x, center.z, x2, z2, a.halfWidth, a.halfLength,
                vA.x, vA.z, vB.x, vB.z, vC.x, vC.z, normalYZ);
        if (candidate < depth)
            normal.set(normalYZ[0], 0, normalYZ[1]);
        depth = Math.min(depth, candidate);
        // A.Z x edge
        candidate = testBoxEdgeAgainstTriangleEdge(e.x, e.y, center.x, center.y, x2, y2, a.halfWidth, a.halfHeight,
                vA.x, vA.y, vB.x, vB.y, vC.x, vC.y, normalYZ);
        if (candidate < depth)
            normal.set(normalYZ[0], normalYZ[1], 0);
        return Math.min(depth, candidate);
    }

    private void select(float depthCandidate, Vector3 normalCandidate) {
        if (depthCandidate < depth)
            localNormal.set(normalCandidate);
        depth = Math.min(depth, depthCandidate);
    }

    private void select(float depthCandidate, float nx, float ny, float nz) {
        if (depthCandidate < depth)
            localNormal.set(nx, ny, nz);
        depth = Math.min(depth, depthCandidate);
    }

    private void add(Vector3 pointOnTriangle, int featureId) {
        float ox = pointOnTriangle.x - localTriangleCenter.x, oy = pointOnTriangle.y - localTriangleCenter.y, oz = pointOnTriangle.z - localTriangleCenter.z;
        candidates.add(ox * triangleTangentX.x + oy * triangleTangentX.y + oz * triangleTangentX.z,
                ox * triangleTangentY.x + oy * triangleTangentY.y + oz * triangleTangentY.z, featureId);
    }

    private float clipMin, clipMax;

    /** Port of ClipTriangleEdgeAgainstPlanes; writes {@link #clipMin}/{@link #clipMax}. */
    private void clipTriangleEdgeAgainstPlanes(Vector3 edgeDirection, Vector3 edgeStartToV00, Vector3 edgeStartToV11, Vector3 boxEdgePlaneNormal) {
        float distance0 = Vector3.dot(edgeStartToV00, boxEdgePlaneNormal);
        float distance1 = Vector3.dot(edgeStartToV11, boxEdgePlaneNormal);
        float velocity = Vector3.dot(boxEdgePlaneNormal, edgeDirection);
        float inverseVelocity = 1f / velocity;
        // Opposing signs: the edge start lies between the two planes.
        boolean edgeStartIsInside = distance0 * distance1 <= 0;
        boolean dontUseFallback = Math.abs(velocity) > 1e-15f;
        float t0 = distance0 * inverseVelocity;
        float t1 = distance1 * inverseVelocity;
        if (dontUseFallback) {
            clipMin = Math.min(t0, t1);
            clipMax = Math.max(t0, t1);
        } else {
            clipMin = edgeStartIsInside ? -Float.MAX_VALUE : Float.MAX_VALUE;
            clipMax = edgeStartIsInside ? Float.MAX_VALUE : -Float.MAX_VALUE;
        }
    }

    /** Port of ClipTriangleEdgeAgainstBoxFace. */
    private void clipTriangleEdgeAgainstBoxFace(Vector3 edgeStart, Vector3 edgeDirection, int edgeId) {
        Vector3 toV00 = s0.sub(v00, edgeStart);
        Vector3 toV11 = s1.sub(v11, edgeStart);
        clipTriangleEdgeAgainstPlanes(edgeDirection, toV00, toV11, edgePlaneNormalX);
        float minX = clipMin, maxX = clipMax;
        clipTriangleEdgeAgainstPlanes(edgeDirection, toV00, toV11, edgePlaneNormalY);
        float min = Math.max(minX, clipMin);
        float max = Math.min(1, Math.min(maxX, clipMax));
        // The min endpoint is used only strictly inside the edge (so a shared vertex is not added twice), the max
        // endpoint inclusively.
        if (candidates.count < 6 && max - min >= 1e-5f && min < 1 && min > 0)
            add(s2.set(edgeStart).addScaled(edgeDirection, min), edgeId);
        if (candidates.count < 6 && max >= min && max <= 1 && max >= 0)
            add(s2.set(edgeStart).addScaled(edgeDirection, max), edgeId + 8);
    }

    /** Port of AddBoxVertex: casts the box vertex onto the triangle plane along the contact normal and keeps it if contained. */
    private void addBoxVertex(Vector3 v, float inverseNormalDot, int featureId) {
        float planeDistance = Vector3.dot(triangleNormal, s0.sub(v, vA));
        // The contact normal points from the triangle to the box, so subtract.
        Vector3 vOnPlane = s1.set(v).addScaled(localNormal, -planeDistance * inverseNormalDot);
        float abDot = Vector3.dot(s2.sub(vOnPlane, vA), abEdgePlaneNormal);
        float caDot = Vector3.dot(s2, caEdgePlaneNormal);
        float bcDot = Vector3.dot(s2.sub(vOnPlane, vB), bcEdgePlaneNormal);
        if (abDot >= 0 && bcDot >= 0 && caDot >= 0)
            add(vOnPlane, featureId);
    }

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Box a = (Box) shapeA;
        Triangle b = (Triangle) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationA, worldRA);
        Matrix3x3.createFromQuaternion(orientationB, worldRB);
        Matrix3x3.multiplyByTransposed(worldRB, worldRA, rB);
        Matrix3x3.transformTranspose(offsetB, worldRA, localOffsetB);
        Matrix3x3.transform(b.a, rB, vA).add(localOffsetB);
        Matrix3x3.transform(b.b, rB, vB).add(localOffsetB);
        Matrix3x3.transform(b.c, rB, vC).add(localOffsetB);
        localTriangleCenter.set(vA).add(vB).add(vC).scale(1f / 3f);
        ab.sub(vB, vA);
        bc.sub(vC, vB);
        ca.sub(vA, vC);

        // Edge-edge axes.
        depth = testBoxEdgesAgainstTriangleEdge(a, ab, localTriangleCenter, localNormal);
        select(testBoxEdgesAgainstTriangleEdge(a, bc, localTriangleCenter, candidateNormal), candidateNormal);
        select(testBoxEdgesAgainstTriangleEdge(a, ca, localTriangleCenter, candidateNormal), candidateNormal);

        // Box face normals (the interval depth does not depend on the sign).
        float xNormalSign = localTriangleCenter.x < 0 ? 1 : -1;
        float yNormalSign = localTriangleCenter.y < 0 ? 1 : -1;
        float zNormalSign = localTriangleCenter.z < 0 ? 1 : -1;
        select(depthForInterval(a.halfWidth, vA.x, vB.x, vC.x), xNormalSign, 0, 0);
        select(depthForInterval(a.halfHeight, vA.y, vB.y, vC.y), 0, yNormalSign, 0);
        select(depthForInterval(a.halfLength, vA.z, vB.z, vC.z), 0, 0, zNormalSign);

        // Triangle face normal, calibrated to point from B to A (the back face test uses the uncalibrated one).
        triangleNormal.cross(ab, ca);
        float triangleNormalLength = triangleNormal.length();
        triangleNormal.scale(1f / triangleNormalLength);
        float trianglePlaneOffset = Vector3.dot(triangleNormal, localTriangleCenter);
        float triangleFaceDepth = Math.abs(triangleNormal.x) * a.halfWidth + Math.abs(triangleNormal.y) * a.halfHeight + Math.abs(triangleNormal.z) * a.halfLength
                - Math.abs(trianglePlaneOffset);
        float sign = trianglePlaneOffset > 0 ? -1 : 1;
        select(triangleFaceDepth, triangleNormal.x * sign, triangleNormal.y * sign, triangleNormal.z * sign);

        float normalDot = Vector3.dot(localNormal, triangleNormal);
        float minimumDepth = -speculativeMargin;
        float abLengthSquared = ab.lengthSquared();
        float caLengthSquared = ca.lengthSquared();
        float triangleEpsilonScale = Triangle.computeEpsilonScale(abLengthSquared, caLengthSquared);
        boolean nondegenerate = Triangle.isNondegenerate(abLengthSquared, caLengthSquared, triangleNormalLength);
        if (!(nondegenerate && normalDot >= Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD && depth >= minimumDepth))
            return;

        // Box face most aligned with the normal: X > Y > Z priority as in bepu.
        float absNX = Math.abs(localNormal.x), absNY = Math.abs(localNormal.y), absNZ = Math.abs(localNormal.z);
        boolean useAX = absNX > absNY && absNX > absNZ;
        boolean useAY = !useAX && absNY > absNZ;
        boolean useAZ = !(useAX || useAY);
        boolean normalIsNegativeX = localNormal.x < 0, normalIsNegativeY = localNormal.y < 0, normalIsNegativeZ = localNormal.z < 0;
        boxTangentX.set(useAY || useAZ ? 1 : 0, 0, useAX ? 1 : 0);
        boxTangentY.set(0, useAX || useAZ ? 1 : 0, useAY ? 1 : 0);
        boxFaceNormal.set(useAX ? (normalIsNegativeX ? 1 : -1) : 0, useAY ? (normalIsNegativeY ? 1 : -1) : 0, useAZ ? (normalIsNegativeZ ? 1 : -1) : 0);
        float halfExtentX = useAX ? a.halfLength : a.halfWidth;
        float halfExtentY = useAY ? a.halfLength : a.halfHeight;
        float halfExtentZ = useAX ? a.halfWidth : useAY ? a.halfHeight : a.halfLength;
        boxFaceCenter.set(boxFaceNormal).scale(halfExtentZ);
        // Feature ids, matching bepu (including its normal id, which is nonzero only for the negative Y and Z faces).
        int axisIdTangentX = useAX ? 2 : 0;
        int axisIdTangentY = useAY ? 2 : 1;
        int axisIdNormal = useAX ? 0 : useAY ? (normalIsNegativeY ? 1 : 0) : (normalIsNegativeZ ? 2 : 0);
        float epsilonScale = Math.min(Math.max(a.halfWidth, Math.max(a.halfHeight, a.halfLength)), triangleEpsilonScale);

        triangleTangentX.set(ab).scale((float) (1 / Math.sqrt(abLengthSquared)));
        triangleTangentY.cross(triangleTangentX, triangleNormal);

        candidates.clear();
        boxEdgeOffsetX.set(boxTangentX).scale(halfExtentX);
        boxEdgeOffsetY.set(boxTangentY).scale(halfExtentY);
        v00.set(boxFaceCenter).sub(boxEdgeOffsetX).sub(boxEdgeOffsetY);
        v01.set(boxFaceCenter).sub(boxEdgeOffsetX).add(boxEdgeOffsetY);
        v10.set(boxFaceCenter).add(boxEdgeOffsetX).sub(boxEdgeOffsetY);
        v11.set(boxFaceCenter).add(boxEdgeOffsetX).add(boxEdgeOffsetY);

        // Box vertices (port of AddBoxVertices); edge plane normals point inward.
        float vertexNormalDot = Vector3.dot(triangleNormal, localNormal);
        float inverseNormalDot = Math.abs(vertexNormalDot) > 1e-10f ? 1f / vertexNormalDot : Float.MAX_VALUE;
        abEdgePlaneNormal.cross(ab, triangleNormal);
        bcEdgePlaneNormal.cross(bc, triangleNormal);
        caEdgePlaneNormal.cross(ca, triangleNormal);
        addBoxVertex(v00, inverseNormalDot, axisIdNormal);
        addBoxVertex(v01, inverseNormalDot, axisIdNormal + axisIdTangentY);
        addBoxVertex(v10, inverseNormalDot, axisIdNormal + axisIdTangentX);
        addBoxVertex(v11, inverseNormalDot, axisIdNormal + axisIdTangentX + axisIdTangentY);

        // Triangle edges clipped against the box face's edge planes, which contain the box edges and are perpendicular
        // to the contact normal (port of ClipTriangleEdgesAgainstBoxFace).
        edgePlaneNormalX.cross(boxTangentY, localNormal);
        edgePlaneNormalY.cross(boxTangentX, localNormal);
        clipTriangleEdgeAgainstBoxFace(vA, ab, 4);
        clipTriangleEdgeAgainstBoxFace(vB, bc, 5);
        clipTriangleEdgeAgainstBoxFace(vC, ca, 6);

        faceCenterBToFaceCenterA.sub(boxFaceCenter, localTriangleCenter);
        float faceNormalDotNormal = Vector3.dot(boxFaceNormal, localNormal);
        candidates.computeDepths(boxFaceNormal, 1f / faceNormalDotNormal, faceCenterBToFaceCenterA, triangleTangentX, triangleTangentY);
        candidates.reduce(epsilonScale, minimumDepth);

        Matrix3x3.transform(localNormal, worldRA, manifold.normal);
        int faceFlag = normalDot >= MeshReduction.MINIMUM_DOT_FOR_FACE_COLLISION ? MeshReduction.FACE_COLLISION_FLAG : 0;
        for (int i = 0; i < 4; ++i) {
            int c = candidates.reduced[i];
            if (c < 0)
                continue;
            s0.set(localTriangleCenter).addScaled(triangleTangentX, candidates.x[c]).addScaled(triangleTangentY, candidates.y[c]);
            Matrix3x3.transform(s0, worldRA, s1);
            manifold.add(s1, candidates.depth[c], candidates.featureId[c] + (i == 0 ? faceFlag : 0));
        }
    }
}
