package com.codewalker.bepu.utilities;

/** Lower triangle of a symmetric 3x3 matrix. Port of BepuUtilities.Symmetric3x3 (and the scalar lanes of Symmetric3x3Wide). */
public final class Symmetric3x3 {
    public float xx, yx, yy, zx, zy, zz;

    public Symmetric3x3() {
    }

    public Symmetric3x3(float xx, float yx, float yy, float zx, float zy, float zz) {
        this.xx = xx;
        this.yx = yx;
        this.yy = yy;
        this.zx = zx;
        this.zy = zy;
        this.zz = zz;
    }

    public Symmetric3x3 set(Symmetric3x3 m) {
        xx = m.xx;
        yx = m.yx;
        yy = m.yy;
        zx = m.zx;
        zy = m.zy;
        zz = m.zz;
        return this;
    }

    public Symmetric3x3 set(float xx, float yx, float yy, float zx, float zy, float zz) {
        this.xx = xx;
        this.yx = yx;
        this.yy = yy;
        this.zx = zx;
        this.zy = zy;
        this.zz = zz;
        return this;
    }

    public Symmetric3x3 setZero() {
        return set(0, 0, 0, 0, 0, 0);
    }

    public Symmetric3x3 copy() {
        return new Symmetric3x3(xx, yx, yy, zx, zy, zz);
    }

    /** sandwich = transpose(r) * m * r */
    public static Symmetric3x3 rotationSandwich(Matrix3x3 r, Symmetric3x3 m, Symmetric3x3 sandwich) {
        float i11 = r.x.x * m.xx + r.y.x * m.yx + r.z.x * m.zx;
        float i12 = r.x.x * m.yx + r.y.x * m.yy + r.z.x * m.zy;
        float i13 = r.x.x * m.zx + r.y.x * m.zy + r.z.x * m.zz;

        float i21 = r.x.y * m.xx + r.y.y * m.yx + r.z.y * m.zx;
        float i22 = r.x.y * m.yx + r.y.y * m.yy + r.z.y * m.zy;
        float i23 = r.x.y * m.zx + r.y.y * m.zy + r.z.y * m.zz;

        float i31 = r.x.z * m.xx + r.y.z * m.yx + r.z.z * m.zx;
        float i32 = r.x.z * m.yx + r.y.z * m.yy + r.z.z * m.zy;
        float i33 = r.x.z * m.zx + r.y.z * m.zy + r.z.z * m.zz;

        return sandwich.set(
                i11 * r.x.x + i12 * r.y.x + i13 * r.z.x,
                i21 * r.x.x + i22 * r.y.x + i23 * r.z.x,
                i21 * r.x.y + i22 * r.y.y + i23 * r.z.y,
                i31 * r.x.x + i32 * r.y.x + i33 * r.z.x,
                i31 * r.x.y + i32 * r.y.y + i33 * r.z.y,
                i31 * r.x.z + i32 * r.y.z + i33 * r.z.z);
    }

    public static float determinant(Symmetric3x3 m) {
        float m11 = m.yy * m.zz - m.zy * m.zy;
        float m21 = m.zy * m.zx - m.zz * m.yx;
        float m31 = m.yx * m.zy - m.zx * m.yy;
        return m11 * m.xx + m21 * m.yx + m31 * m.zx;
    }

    public static Symmetric3x3 invert(Symmetric3x3 m, Symmetric3x3 inverse) {
        float m11 = m.yy * m.zz - m.zy * m.zy;
        float m21 = m.zy * m.zx - m.zz * m.yx;
        float m31 = m.yx * m.zy - m.zx * m.yy;
        float determinantInverse = 1f / (m11 * m.xx + m21 * m.yx + m31 * m.zx);
        float m22 = m.zz * m.xx - m.zx * m.zx;
        float m32 = m.zx * m.yx - m.xx * m.zy;
        float m33 = m.xx * m.yy - m.yx * m.yx;
        return inverse.set(
                m11 * determinantInverse,
                m21 * determinantInverse,
                m22 * determinantInverse,
                m31 * determinantInverse,
                m32 * determinantInverse,
                m33 * determinantInverse);
    }

    /** Invert that produces zero for singular matrices, matching Symmetric3x3Wide.Invert's degenerate behavior closely enough for inertia use. */
    public static Symmetric3x3 invertSafely(Symmetric3x3 m, Symmetric3x3 inverse) {
        float det = determinant(m);
        if (det == 0 || !Float.isFinite(det)) {
            return inverse.setZero();
        }
        return invert(m, inverse);
    }

    public static Symmetric3x3 add(Symmetric3x3 a, Symmetric3x3 b, Symmetric3x3 result) {
        return result.set(a.xx + b.xx, a.yx + b.yx, a.yy + b.yy, a.zx + b.zx, a.zy + b.zy, a.zz + b.zz);
    }

    public static Symmetric3x3 subtract(Symmetric3x3 a, Symmetric3x3 b, Symmetric3x3 result) {
        return result.set(a.xx - b.xx, a.yx - b.yx, a.yy - b.yy, a.zx - b.zx, a.zy - b.zy, a.zz - b.zz);
    }

    public static Symmetric3x3 scale(Symmetric3x3 m, float s, Symmetric3x3 result) {
        return result.set(m.xx * s, m.yx * s, m.yy * s, m.zx * s, m.zy * s, m.zz * s);
    }

    public static Symmetric3x3 multiply(Symmetric3x3 a, Symmetric3x3 b, Symmetric3x3 result) {
        float ayxbyx = a.yx * b.yx;
        float azxbzx = a.zx * b.zx;
        float azybzy = a.zy * b.zy;
        return result.set(
                a.xx * b.xx + ayxbyx + azxbzx,
                a.yx * b.xx + a.yy * b.yx + a.zy * b.zx,
                ayxbyx + a.yy * b.yy + azybzy,
                a.zx * b.xx + a.zy * b.yx + a.zz * b.zx,
                a.zx * b.yx + a.zy * b.yy + a.zz * b.zy,
                azxbzx + azybzy + a.zz * b.zz);
    }

    /** result = a * b where a is a general 3x3 matrix. */
    public static Matrix3x3 multiply(Matrix3x3 a, Symmetric3x3 b, Matrix3x3 result) {
        float rxx = a.x.x * b.xx + a.x.y * b.yx + a.x.z * b.zx;
        float rxy = a.x.x * b.yx + a.x.y * b.yy + a.x.z * b.zy;
        float rxz = a.x.x * b.zx + a.x.y * b.zy + a.x.z * b.zz;
        float ryx = a.y.x * b.xx + a.y.y * b.yx + a.y.z * b.zx;
        float ryy = a.y.x * b.yx + a.y.y * b.yy + a.y.z * b.zy;
        float ryz = a.y.x * b.zx + a.y.y * b.zy + a.y.z * b.zz;
        float rzx = a.z.x * b.xx + a.z.y * b.yx + a.z.z * b.zx;
        float rzy = a.z.x * b.yx + a.z.y * b.yy + a.z.z * b.zy;
        float rzz = a.z.x * b.zx + a.z.y * b.zy + a.z.z * b.zz;
        result.x.set(rxx, rxy, rxz);
        result.y.set(ryx, ryy, ryz);
        result.z.set(rzx, rzy, rzz);
        return result;
    }

    /** result = v * m. Safe if result == v. */
    public static Vector3 transform(Vector3 v, Symmetric3x3 m, Vector3 result) {
        float rx = v.x * m.xx + v.y * m.yx + v.z * m.zx;
        float ry = v.x * m.yx + v.y * m.yy + v.z * m.zy;
        float rz = v.x * m.zx + v.y * m.zy + v.z * m.zz;
        return result.set(rx, ry, rz);
    }

    /** Computes v * m * transpose(v). */
    /**
     * Computes transpose(skew(v)) * m * skew(v), where skew(v) is the cross product matrix of v.
     * Port of Symmetric3x3Wide.SkewSandwichWithoutOverlap; alias-safe.
     */
    public static Symmetric3x3 skewSandwich(Vector3 v, Symmetric3x3 m, Symmetric3x3 sandwich) {
        float xzy = v.x * m.zy;
        float yzx = v.y * m.zx;
        float zyx = v.z * m.yx;
        float ixx = yzx - zyx;
        float ixy = v.y * m.zy - v.z * m.yy;
        float ixz = v.y * m.zz - v.z * m.zy;
        float iyx = v.z * m.xx - v.x * m.zx;
        float iyy = zyx - xzy;
        float iyz = v.z * m.zx - v.x * m.zz;
        float izx = v.x * m.yx - v.y * m.xx;
        float izy = v.x * m.yy - v.y * m.yx;
        float izz = xzy - yzx;
        return sandwich.set(
                v.y * ixz - v.z * ixy,
                v.y * iyz - v.z * iyy,
                v.z * iyx - v.x * iyz,
                v.y * izz - v.z * izy,
                v.z * izx - v.x * izz,
                v.x * izy - v.y * izx);
    }

    public static float vectorSandwich(Vector3 v, Symmetric3x3 m) {
        float x = v.x * m.xx + v.y * m.yx + v.z * m.zx;
        float y = v.x * m.yx + v.y * m.yy + v.z * m.zy;
        float z = v.x * m.zx + v.y * m.zy + v.z * m.zz;
        return x * v.x + y * v.y + z * v.z;
    }

    /** sandwich = transpose(m) * s * m? No: computes m * s * transpose(m) for a 3x3 m, as in Symmetric3x3Wide.MatrixSandwich (Matrix3x3 overload). */
    public static Symmetric3x3 matrixSandwich(Matrix3x3 m, Symmetric3x3 t, Symmetric3x3 result) {
        float ixx = m.x.x * t.xx + m.x.y * t.yx + m.x.z * t.zx;
        float ixy = m.x.x * t.yx + m.x.y * t.yy + m.x.z * t.zy;
        float ixz = m.x.x * t.zx + m.x.y * t.zy + m.x.z * t.zz;
        float iyx = m.y.x * t.xx + m.y.y * t.yx + m.y.z * t.zx;
        float iyy = m.y.x * t.yx + m.y.y * t.yy + m.y.z * t.zy;
        float iyz = m.y.x * t.zx + m.y.y * t.zy + m.y.z * t.zz;
        float izx = m.z.x * t.xx + m.z.y * t.yx + m.z.z * t.zx;
        float izy = m.z.x * t.yx + m.z.y * t.yy + m.z.z * t.zy;
        float izz = m.z.x * t.zx + m.z.y * t.zy + m.z.z * t.zz;
        return result.set(
                ixx * m.x.x + ixy * m.x.y + ixz * m.x.z,
                iyx * m.x.x + iyy * m.x.y + iyz * m.x.z,
                iyx * m.y.x + iyy * m.y.y + iyz * m.y.z,
                izx * m.x.x + izy * m.x.y + izz * m.x.z,
                izx * m.y.x + izy * m.y.y + izz * m.y.z,
                izx * m.z.x + izy * m.z.y + izz * m.z.z);
    }

    @Override
    public String toString() {
        return "x: " + xx + ", y: " + yx + ", " + yy + ", z: " + zx + ", " + zy + ", " + zz;
    }
}
