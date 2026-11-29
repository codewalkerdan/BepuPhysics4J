package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Inertia of triangle meshes, either as closed solids (tetrahedra from the origin to every triangle) or as open
 * surfaces (thin triangles). Port of BepuPhysics.Collidables.MeshInertiaHelper.
 */
public final class MeshInertiaHelper {
    private MeshInertiaHelper() {
    }

    /** Supplies triangles one after another. Port of ITriangleSource. */
    public interface TriangleSource {
        /** Fills a, b and c with the next triangle and returns true, or returns false when there are no more. */
        boolean getNextTriangle(Vector3 a, Vector3 b, Vector3 c);
    }

    /** Result of {@link #computeClosedInertia} and {@link #computeOpenInertia}. */
    public static final class MassProperties {
        /** Volume (closed) or area (open). */
        public float measure;
        public final Symmetric3x3 inertia = new Symmetric3x3();
        public final Vector3 center = new Vector3();
    }

    /** Inertia of the tetrahedron (0, a, b, c) about the origin with the given mass. */
    public static void computeTetrahedronContribution(Vector3 a, Vector3 b, Vector3 c, float mass, Symmetric3x3 inertiaTensor) {
        float diagonalScaling = mass * (6f / 60f);
        inertiaTensor.xx = diagonalScaling * (
                a.y * a.y + a.z * a.z + b.y * b.y + b.z * b.z + c.y * c.y + c.z * c.z +
                        b.y * c.y + b.z * c.z +
                        a.y * (b.y + c.y) + a.z * (b.z + c.z));
        inertiaTensor.yy = diagonalScaling * (
                a.x * a.x + a.z * a.z + b.x * b.x + b.z * b.z + c.x * c.x + c.z * c.z +
                        b.x * c.x + b.z * c.z +
                        a.x * (b.x + c.x) + a.z * (b.z + c.z));
        inertiaTensor.zz = diagonalScaling * (
                a.x * a.x + a.y * a.y + b.x * b.x + b.y * b.y + c.x * c.x + c.y * c.y +
                        b.x * c.x + b.y * c.y +
                        a.x * (b.x + c.x) + a.y * (b.y + c.y));
        float offScaling = mass * (6f / 120f);
        inertiaTensor.yx = offScaling * (
                -2 * b.x * b.y - 2 * c.x * c.y -
                        b.y * c.x - b.x * c.y -
                        a.y * (b.x + c.x) - a.x * (2 * a.y + b.y + c.y));
        inertiaTensor.zx = offScaling * (
                -2 * b.x * b.z - 2 * c.x * c.z -
                        b.z * c.x - b.x * c.z -
                        a.z * (b.x + c.x) - a.x * (2 * a.z + b.z + c.z));
        inertiaTensor.zy = offScaling * (
                -2 * b.y * b.z - 2 * c.y * c.z -
                        b.z * c.y - b.y * c.z -
                        a.z * (b.y + c.y) - a.y * (2 * a.z + b.z + c.z));
    }

    /** Signed volume of the tetrahedron (0, a, b, c); positive for triangles wound clockwise seen from outside, as bepu's meshes are. */
    public static float computeTetrahedronVolume(Vector3 a, Vector3 b, Vector3 c) {
        float crossX = b.y * a.z - b.z * a.y, crossY = b.z * a.x - b.x * a.z, crossZ = b.x * a.y - b.y * a.x;
        return (1f / 6f) * (crossX * c.x + crossY * c.y + crossZ * c.z);
    }

    /**
     * Port of the ComputeClosedInertia overload with a center: inertia about the origin (not the center) of the solid
     * bounded by the triangles, its volume and center of mass.
     */
    public static MassProperties computeClosedInertia(TriangleSource triangles, float mass) {
        MassProperties result = new MassProperties();
        Vector3 a = new Vector3(), b = new Vector3(), c = new Vector3();
        Symmetric3x3 contribution = new Symmetric3x3();
        float volume = 0;
        Symmetric3x3 summed = new Symmetric3x3();
        while (triangles.getNextTriangle(a, b, c)) {
            float tVolume = computeTetrahedronVolume(a, b, c);
            computeTetrahedronContribution(a, b, c, tVolume, contribution);
            Symmetric3x3.add(summed, contribution, summed);
            volume += tVolume;
            result.center.x += (a.x + b.x + c.x) * tVolume;
            result.center.y += (a.y + b.y + c.y) * tVolume;
            result.center.z += (a.z + b.z + c.z) * tVolume;
        }
        float inverseVolume = 1f / volume;
        result.center.scale(inverseVolume * 0.25f);
        Symmetric3x3.scale(summed, mass * inverseVolume, result.inertia);
        result.measure = volume;
        return result;
    }

    /** Inertia about the origin of the thin triangle (a, b, c) with the given mass. */
    public static void computeTriangleContribution(Vector3 a, Vector3 b, Vector3 c, float mass, Symmetric3x3 inertiaTensor) {
        float diagonalScaling = mass * (2f / 12f);
        inertiaTensor.xx = diagonalScaling * (
                a.y * a.y + a.z * a.z + b.y * b.y + b.z * b.z + c.y * c.y + c.z * c.z +
                        a.y * b.y + a.z * b.z + a.y * c.y + b.y * c.y + a.z * c.z + b.z * c.z);
        inertiaTensor.yy = diagonalScaling * (
                a.x * a.x + a.z * a.z + b.x * b.x + b.z * b.z + c.x * c.x + c.z * c.z +
                        a.x * b.x + a.z * b.z + a.x * c.x + b.x * c.x + a.z * c.z + b.z * c.z);
        inertiaTensor.zz = diagonalScaling * (
                a.x * a.x + a.y * a.y + b.x * b.x + b.y * b.y + c.x * c.x + c.y * c.y +
                        a.x * b.x + a.y * b.y + a.x * c.x + b.x * c.x + a.y * c.y + b.y * c.y);
        float offScaling = mass * (2f / 24f);
        inertiaTensor.yx = offScaling * (-a.y * (b.x + c.x) - b.y * (2 * b.x + c.x) - (b.x + 2 * c.x) * c.y - a.x * (2 * a.y + b.y + c.y));
        inertiaTensor.zx = offScaling * (-a.z * (b.x + c.x) - b.z * (2 * b.x + c.x) - (b.x + 2 * c.x) * c.z - a.x * (2 * a.z + b.z + c.z));
        inertiaTensor.zy = offScaling * (-a.z * (b.y + c.y) - b.z * (2 * b.y + c.y) - (b.y + 2 * c.y) * c.z - a.y * (2 * a.z + b.z + c.z));
    }

    public static float computeTriangleArea(Vector3 a, Vector3 b, Vector3 c) {
        Vector3 ab = new Vector3().sub(b, a), ac = new Vector3().sub(c, a);
        return 0.5f * new Vector3().cross(ab, ac).length();
    }

    /** Port of the ComputeOpenInertia overload with a center: inertia about the origin of the triangles as a thin shell, their area and center. */
    public static MassProperties computeOpenInertia(TriangleSource triangles, float mass) {
        MassProperties result = new MassProperties();
        Vector3 a = new Vector3(), b = new Vector3(), c = new Vector3();
        Symmetric3x3 contribution = new Symmetric3x3();
        float area = 0;
        while (triangles.getNextTriangle(a, b, c)) {
            float tArea = computeTriangleArea(a, b, c);
            computeTriangleContribution(a, b, c, tArea, contribution);
            area += tArea;
            result.center.x += tArea * (a.x + b.x + c.x);
            result.center.y += tArea * (a.y + b.y + c.y);
            result.center.z += tArea * (a.z + b.z + c.z);
            Symmetric3x3.add(contribution, result.inertia, result.inertia);
        }
        float inverseArea = 1f / area;
        result.center.scale(inverseArea * (1f / 3f));
        Symmetric3x3.scale(result.inertia, mass * inverseArea, result.inertia);
        result.measure = area;
        return result;
    }

    /**
     * Port of GetInertiaOffset: the term to add to an inertia tensor about the origin to get the tensor about
     * {@code offset} (the center of mass) for the given mass.
     */
    public static Symmetric3x3 getInertiaOffset(float mass, Vector3 offset, Symmetric3x3 inertiaOffset) {
        float sx = offset.x * offset.x, sy = offset.y * offset.y, sz = offset.z * offset.z;
        float diagonal = sx + sy + sz;
        inertiaOffset.xx = mass * (sx - diagonal);
        inertiaOffset.yx = mass * (offset.x * offset.y);
        inertiaOffset.yy = mass * (sy - diagonal);
        inertiaOffset.zx = mass * (offset.x * offset.z);
        inertiaOffset.zy = mass * (offset.y * offset.z);
        inertiaOffset.zz = mass * (sz - diagonal);
        return inertiaOffset;
    }
}
