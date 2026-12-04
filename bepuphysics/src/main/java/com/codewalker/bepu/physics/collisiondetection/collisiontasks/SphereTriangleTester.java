package com.codewalker.bepu.physics.collisiondetection.collisiontasks;

import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.ConvexPairTester;
import com.codewalker.bepu.physics.collisiondetection.MeshReduction;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of SphereTriangleTester: one contact at the closest point on the (one sided) triangle. Deviates from bepu in the
 * back face test (see the comment there).
 */
public final class SphereTriangleTester implements ConvexPairTester {
    @Override
    public ConvexPairTester createWorkerCopy() {
        return new SphereTriangleTester();
    }

    /**
     * Reproduces bepu's back face test (world space normal against the local triangle normal) instead of the corrected
     * one. Only for comparisons against bepu's output (the reference tests); leave false otherwise.
     */
    public static volatile boolean referenceBackFaceTest;

    private final Matrix3x3 rB = new Matrix3x3();
    private final Vector3 localOffsetB = new Vector3();
    private final Vector3 ab = new Vector3(), ac = new Vector3(), bc = new Vector3(), pa = new Vector3();
    private final Vector3 localTriangleNormal = new Vector3();
    private final Vector3 paxab = new Vector3(), acxpa = new Vector3();
    private final Vector3 closest = new Vector3(), offsetA = new Vector3(), normal = new Vector3();

    @Override
    public void test(IConvexShape shapeA, IConvexShape shapeB, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB, ConvexContactManifold manifold) {
        Sphere a = (Sphere) shapeA;
        Triangle b = (Triangle) shapeB;
        manifold.count = 0;
        Matrix3x3.createFromQuaternion(orientationB, rB);
        Matrix3x3.transformTranspose(offsetB, rB, localOffsetB);
        ab.sub(b.b, b.a);
        ac.sub(b.c, b.a);
        // pa = a - p, where p (the sphere center) is at -localOffsetB.
        pa.set(b.a).add(localOffsetB);
        localTriangleNormal.cross(ab, ac);
        float triangleNormalLength = localTriangleNormal.length();
        float inverseTriangleNormalLength = 1f / triangleNormalLength;
        localTriangleNormal.scale(inverseTriangleNormalLength);
        // Edge plane tests; the bc test comes from the barycentric sum.
        paxab.cross(pa, ab);
        acxpa.cross(ac, pa);
        float edgePlaneTestAB = Vector3.dot(paxab, localTriangleNormal);
        float edgePlaneTestAC = Vector3.dot(acxpa, localTriangleNormal);
        float edgePlaneTestBC = 1 - (edgePlaneTestAB + edgePlaneTestAC) * inverseTriangleNormalLength;
        boolean outsideAB = edgePlaneTestAB < 0;
        boolean outsideAC = edgePlaneTestAC < 0;
        boolean outsideBC = edgePlaneTestBC < 0;
        if (outsideAB || outsideAC || outsideBC) {
            // Closest point on the selected edge (bc beats ac beats ab, as in bepu's selects).
            Vector3 edgeDirection = outsideBC ? bc.sub(b.c, b.b) : outsideAC ? ac : ab;
            Vector3 edgeStart = outsideBC ? b.b : b.a;
            // negativeEdgeStartToP = localOffsetB + edgeStart
            float negativeOffsetDotEdge = Vector3.dot(localOffsetB, edgeDirection) + Vector3.dot(edgeStart, edgeDirection);
            float edgeDotEdge = Vector3.dot(edgeDirection, edgeDirection);
            float edgeScale = Math.max(0, Math.min(1, -negativeOffsetDotEdge / edgeDotEdge));
            closest.set(edgeStart).addScaled(edgeDirection, edgeScale);
        } else {
            // Project the sphere center onto the face.
            float paN = Vector3.dot(localTriangleNormal, pa);
            closest.set(localTriangleNormal).scale(paN).sub(localOffsetB);
        }
        int featureId = outsideAB || outsideAC || outsideBC ? 0 : MeshReduction.FACE_COLLISION_FLAG;
        Matrix3x3.transform(closest, rB, offsetA).add(offsetB);
        float distance = offsetA.length();
        normal.set(offsetA).scale(-1f / distance);
        float depth = a.radius - distance;
        manifold.normal.set(normal);
        // DEVIATION: bepu dots the local triangle normal with the world space manifold normal, so the back face test is
        // wrong whenever the triangle is rotated (e.g. any rotated mesh). The normal is brought into local space here.
        float faceNormalDotLocalNormal = referenceBackFaceTest
                ? Vector3.dot(localTriangleNormal, normal)
                : Vector3.dot(localTriangleNormal, Matrix3x3.transformTranspose(normal, rB, paxab));
        boolean nondegenerate = Triangle.isNondegenerate(ab.lengthSquared(), ac.lengthSquared(), triangleNormalLength);
        if (distance > 0 && nondegenerate
                && faceNormalDotLocalNormal <= -Triangle.BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD
                && depth >= -speculativeMargin)
            manifold.add(offsetA, depth, featureId);
    }
}
