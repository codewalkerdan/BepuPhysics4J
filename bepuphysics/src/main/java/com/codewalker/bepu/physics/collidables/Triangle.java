package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Triangle shape. Port of BepuPhysics.Collidables.Triangle (and the constants of TriangleWide).
 * <p>
 * Triangles are one sided: the solid side faces along {@code cross(ac, ab)}, i.e. the vertices appear clockwise when
 * seen from the solid side. Contacts that would push the other shape through the back face are rejected, and rays only
 * hit the front face. The vertices are relative to the shape's position; for a body the triangle should be centered
 * on its center of mass (the inertia is computed about the local origin).
 */
public final class Triangle implements IConvexShape {
    public static final int ID = 3;
    /** Contacts whose normal is farther than this from the face normal (dot below it) on the back side are rejected. */
    public static final float BACKFACE_NORMAL_DOT_REJECTION_THRESHOLD = -1e-2f;
    /** Triangles with |ab x ac| at or below this times the longest of ab/ca are treated as degenerate and generate no contacts. */
    public static final float DEGENERATE_TRIANGLE_EPSILON = 1e-6f;

    public final Vector3 a = new Vector3();
    public final Vector3 b = new Vector3();
    public final Vector3 c = new Vector3();

    /** Degenerate triangle with all vertices at the origin; for scratch instances that are filled in later. */
    public Triangle() {
    }

    public Triangle set(Vector3 a, Vector3 b, Vector3 c) {
        this.a.set(a);
        this.b.set(b);
        this.c.set(c);
        return this;
    }

    public Triangle(Vector3 a, Vector3 b, Vector3 c) {
        this.a.set(a);
        this.b.set(b);
        this.c.set(c);
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Triangle copy() {
        return new Triangle(a, b, c);
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Matrix3x3 basis = Matrix3x3.createFromQuaternion(orientation);
        Vector3 worldA = Matrix3x3.transform(a, basis, new Vector3());
        Vector3 worldB = Matrix3x3.transform(b, basis, new Vector3());
        Vector3 worldC = Matrix3x3.transform(c, basis, new Vector3());
        min.set(worldA).min(worldB).min(worldC);
        max.set(worldA).max(worldB).max(worldC);
    }

    @Override
    public float maximumRadius() {
        return (float) Math.sqrt(Math.max(a.lengthSquared(), Math.max(b.lengthSquared(), c.lengthSquared())));
    }

    /** Bepu reports the maximum radius as the angular expansion for triangles. */
    @Override
    public float maximumAngularExpansion() {
        return maximumRadius();
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        Symmetric3x3 inertiaTensor = new Symmetric3x3();
        computeTriangleContribution(a, b, c, mass, inertiaTensor);
        BodyInertia inertia = new BodyInertia();
        Symmetric3x3.invert(inertiaTensor, inertia.inverseInertiaTensor);
        inertia.inverseMass = 1f / mass;
        return inertia;
    }

    /** Inertia of a thin triangle with the given mass about the origin. Port of MeshInertiaHelper.ComputeTriangleContribution. */
    public static void computeTriangleContribution(Vector3 a, Vector3 b, Vector3 c, float mass, Symmetric3x3 t) {
        float diagonalScaling = mass * (2f / 12f);
        t.xx = diagonalScaling * (a.y * a.y + a.z * a.z + b.y * b.y + b.z * b.z + c.y * c.y + c.z * c.z
                + a.y * b.y + a.z * b.z + a.y * c.y + b.y * c.y + a.z * c.z + b.z * c.z);
        t.yy = diagonalScaling * (a.x * a.x + a.z * a.z + b.x * b.x + b.z * b.z + c.x * c.x + c.z * c.z
                + a.x * b.x + a.z * b.z + a.x * c.x + b.x * c.x + a.z * c.z + b.z * c.z);
        t.zz = diagonalScaling * (a.x * a.x + a.y * a.y + b.x * b.x + b.y * b.y + c.x * c.x + c.y * c.y
                + a.x * b.x + a.y * b.y + a.x * c.x + b.x * c.x + a.y * c.y + b.y * c.y);
        float offScaling = mass * (2f / 24f);
        t.yx = offScaling * (-a.y * (b.x + c.x) - b.y * (2 * b.x + c.x) - (b.x + 2 * c.x) * c.y - a.x * (2 * a.y + b.y + c.y));
        t.zx = offScaling * (-a.z * (b.x + c.x) - b.z * (2 * b.x + c.x) - (b.x + 2 * c.x) * c.z - a.x * (2 * a.z + b.z + c.z));
        t.zy = offScaling * (-a.z * (b.y + c.y) - b.z * (2 * b.y + c.y) - (b.y + 2 * c.y) * c.z - a.y * (2 * a.z + b.z + c.z));
    }

    /**
     * One sided ray test against the triangle (a, b, c) in its local space. Port of Triangle.RayTest. On a hit,
     * {@code normal} receives the unit face normal and the return value is t; returns NaN on a miss.
     */
    public static float rayTest(Vector3 a, Vector3 b, Vector3 c, Vector3 origin, Vector3 direction, Vector3 normal) {
        Vector3 ab = new Vector3().sub(b, a);
        Vector3 ac = new Vector3().sub(c, a);
        normal.cross(ac, ab);
        float dn = -Vector3.dot(direction, normal);
        if (dn <= 0)
            return Float.NaN;
        Vector3 ao = new Vector3().sub(origin, a);
        float t = Vector3.dot(ao, normal);
        if (t < 0)
            return Float.NaN;
        Vector3 aoxd = new Vector3().cross(ao, direction);
        float v = -Vector3.dot(ac, aoxd);
        if (v < 0 || v > dn)
            return Float.NaN;
        float w = Vector3.dot(ab, aoxd);
        if (w < 0 || v + w > dn)
            return Float.NaN;
        normal.scale(1f / normal.length());
        return t / dn;
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation);
        Vector3 localOffset = Matrix3x3.transformTranspose(new Vector3().sub(origin, pose.position), orientation, new Vector3());
        Vector3 localDirection = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        Vector3 normal = new Vector3();
        float t = rayTest(a, b, c, localOffset, localDirection, normal);
        if (Float.isNaN(t))
            return false;
        hit.t = t;
        Matrix3x3.transform(normal, orientation, hit.normal);
        return true;
    }

    /** Port of TriangleWide.ComputeTriangleEpsilonScale. */
    public static float computeEpsilonScale(float abLengthSquared, float caLengthSquared) {
        return (float) Math.sqrt(Math.max(abLengthSquared, caLengthSquared));
    }

    /** Port of TriangleWide.ComputeNondegenerateTriangleMask: true when the triangle has enough area to collide. */
    public static boolean isNondegenerate(float abLengthSquared, float caLengthSquared, float triangleNormalLength) {
        return triangleNormalLength > DEGENERATE_TRIANGLE_EPSILON * computeEpsilonScale(abLengthSquared, caLengthSquared);
    }

    @Override
    public String toString() {
        return "Triangle(" + a + ", " + b + ", " + c + ")";
    }
}
