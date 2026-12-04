package com.codewalker.bepu.utilities;

/**
 * 3x3 matrix stored as three row vectors, port of BepuUtilities.Matrix3x3.
 * Vectors are treated as row vectors: {@code transform(v, m) = v.x * m.x + v.y * m.y + v.z * m.z}.
 */
public final class Matrix3x3 {
    public final Vector3 x = new Vector3();
    public final Vector3 y = new Vector3();
    public final Vector3 z = new Vector3();

    public Matrix3x3() {
    }

    public Matrix3x3(Vector3 x, Vector3 y, Vector3 z) {
        this.x.set(x);
        this.y.set(y);
        this.z.set(z);
    }

    public static Matrix3x3 identity() {
        return new Matrix3x3().setIdentity();
    }

    public Matrix3x3 setIdentity() {
        x.set(1, 0, 0);
        y.set(0, 1, 0);
        z.set(0, 0, 1);
        return this;
    }

    public Matrix3x3 set(Matrix3x3 m) {
        x.set(m.x);
        y.set(m.y);
        z.set(m.z);
        return this;
    }

    public static Matrix3x3 add(Matrix3x3 a, Matrix3x3 b, Matrix3x3 result) {
        result.x.add(a.x, b.x);
        result.y.add(a.y, b.y);
        result.z.add(a.z, b.z);
        return result;
    }

    public static Matrix3x3 subtract(Matrix3x3 a, Matrix3x3 b, Matrix3x3 result) {
        result.x.sub(a.x, b.x);
        result.y.sub(a.y, b.y);
        result.z.sub(a.z, b.z);
        return result;
    }

    public static Matrix3x3 scale(Matrix3x3 m, float scale, Matrix3x3 result) {
        result.x.scale(m.x, scale);
        result.y.scale(m.y, scale);
        result.z.scale(m.z, scale);
        return result;
    }

    public static Matrix3x3 transpose(Matrix3x3 m, Matrix3x3 result) {
        float xy = m.x.y, xz = m.x.z, yz = m.y.z;
        float yx = m.y.x, zx = m.z.x, zy = m.z.y;
        result.x.set(m.x.x, yx, zx);
        result.y.set(xy, m.y.y, zy);
        result.z.set(xz, yz, m.z.z);
        return result;
    }

    public static Matrix3x3 invert(Matrix3x3 m, Matrix3x3 result) {
        float m11 = m.y.y * m.z.z - m.z.y * m.y.z;
        float m21 = m.y.z * m.z.x - m.z.z * m.y.x;
        float m31 = m.y.x * m.z.y - m.z.x * m.y.y;
        float determinantInverse = 1f / (m11 * m.x.x + m21 * m.x.y + m31 * m.x.z);
        float m12 = m.z.y * m.x.z - m.x.y * m.z.z;
        float m22 = m.z.z * m.x.x - m.x.z * m.z.x;
        float m32 = m.z.x * m.x.y - m.x.x * m.z.y;
        float m13 = m.x.y * m.y.z - m.y.y * m.x.z;
        float m23 = m.x.z * m.y.x - m.y.z * m.x.x;
        float m33 = m.x.x * m.y.y - m.y.x * m.x.y;
        result.x.set(m11 * determinantInverse, m12 * determinantInverse, m13 * determinantInverse);
        result.y.set(m21 * determinantInverse, m22 * determinantInverse, m23 * determinantInverse);
        result.z.set(m31 * determinantInverse, m32 * determinantInverse, m33 * determinantInverse);
        return result;
    }

    /** result = v * m. */
    public static Vector3 transform(Vector3 v, Matrix3x3 m, Vector3 result) {
        float rx = v.x * m.x.x + v.y * m.y.x + v.z * m.z.x;
        float ry = v.x * m.x.y + v.y * m.y.y + v.z * m.z.y;
        float rz = v.x * m.x.z + v.y * m.y.z + v.z * m.z.z;
        return result.set(rx, ry, rz);
    }

    /** result = v * transpose(m). */
    public static Vector3 transformTranspose(Vector3 v, Matrix3x3 m, Vector3 result) {
        float rx = Vector3.dot(v, m.x);
        float ry = Vector3.dot(v, m.y);
        float rz = Vector3.dot(v, m.z);
        return result.set(rx, ry, rz);
    }

    /** result = a * b. */
    public static Matrix3x3 multiply(Matrix3x3 a, Matrix3x3 b, Matrix3x3 result) {
        float xx = a.x.x * b.x.x + a.x.y * b.y.x + a.x.z * b.z.x;
        float xy = a.x.x * b.x.y + a.x.y * b.y.y + a.x.z * b.z.y;
        float xz = a.x.x * b.x.z + a.x.y * b.y.z + a.x.z * b.z.z;
        float yx = a.y.x * b.x.x + a.y.y * b.y.x + a.y.z * b.z.x;
        float yy = a.y.x * b.x.y + a.y.y * b.y.y + a.y.z * b.z.y;
        float yz = a.y.x * b.x.z + a.y.y * b.y.z + a.y.z * b.z.z;
        float zx = a.z.x * b.x.x + a.z.y * b.y.x + a.z.z * b.z.x;
        float zy = a.z.x * b.x.y + a.z.y * b.y.y + a.z.z * b.z.y;
        float zz = a.z.x * b.x.z + a.z.y * b.y.z + a.z.z * b.z.z;
        result.x.set(xx, xy, xz);
        result.y.set(yx, yy, yz);
        result.z.set(zx, zy, zz);
        return result;
    }

    /** result = transpose(a) * b (same arithmetic as {@code multiply(transpose(a), b)}, without the temporary). Result may alias. */
    public static Matrix3x3 multiplyTransposed(Matrix3x3 a, Matrix3x3 b, Matrix3x3 result) {
        float xx = a.x.x * b.x.x + a.y.x * b.y.x + a.z.x * b.z.x;
        float xy = a.x.x * b.x.y + a.y.x * b.y.y + a.z.x * b.z.y;
        float xz = a.x.x * b.x.z + a.y.x * b.y.z + a.z.x * b.z.z;
        float yx = a.x.y * b.x.x + a.y.y * b.y.x + a.z.y * b.z.x;
        float yy = a.x.y * b.x.y + a.y.y * b.y.y + a.z.y * b.z.y;
        float yz = a.x.y * b.x.z + a.y.y * b.y.z + a.z.y * b.z.z;
        float zx = a.x.z * b.x.x + a.y.z * b.y.x + a.z.z * b.z.x;
        float zy = a.x.z * b.x.y + a.y.z * b.y.y + a.z.z * b.z.y;
        float zz = a.x.z * b.x.z + a.y.z * b.y.z + a.z.z * b.z.z;
        result.x.set(xx, xy, xz);
        result.y.set(yx, yy, yz);
        result.z.set(zx, zy, zz);
        return result;
    }

    /** result = a * transpose(b) (same arithmetic as {@code multiply(a, transpose(b))}, without the temporary). Result may alias. */
    public static Matrix3x3 multiplyByTransposed(Matrix3x3 a, Matrix3x3 b, Matrix3x3 result) {
        float xx = a.x.x * b.x.x + a.x.y * b.x.y + a.x.z * b.x.z;
        float xy = a.x.x * b.y.x + a.x.y * b.y.y + a.x.z * b.y.z;
        float xz = a.x.x * b.z.x + a.x.y * b.z.y + a.x.z * b.z.z;
        float yx = a.y.x * b.x.x + a.y.y * b.x.y + a.y.z * b.x.z;
        float yy = a.y.x * b.y.x + a.y.y * b.y.y + a.y.z * b.y.z;
        float yz = a.y.x * b.z.x + a.y.y * b.z.y + a.y.z * b.z.z;
        float zx = a.z.x * b.x.x + a.z.y * b.x.y + a.z.z * b.x.z;
        float zy = a.z.x * b.y.x + a.z.y * b.y.y + a.z.z * b.y.z;
        float zz = a.z.x * b.z.x + a.z.y * b.z.y + a.z.z * b.z.z;
        result.x.set(xx, xy, xz);
        result.y.set(yx, yy, yz);
        result.z.set(zx, zy, zz);
        return result;
    }

    public static Matrix3x3 createFromQuaternion(Quaternion q, Matrix3x3 result) {
        float qX2 = q.x + q.x;
        float qY2 = q.y + q.y;
        float qZ2 = q.z + q.z;
        float XX = qX2 * q.x;
        float YY = qY2 * q.y;
        float ZZ = qZ2 * q.z;
        float XY = qX2 * q.y;
        float XZ = qX2 * q.z;
        float XW = qX2 * q.w;
        float YZ = qY2 * q.z;
        float YW = qY2 * q.w;
        float ZW = qZ2 * q.w;
        result.x.set(1 - YY - ZZ, XY + ZW, XZ - YW);
        result.y.set(XY - ZW, 1 - XX - ZZ, YZ + XW);
        result.z.set(XZ + YW, YZ - XW, 1 - XX - YY);
        return result;
    }

    public static Matrix3x3 createFromQuaternion(Quaternion q) {
        return createFromQuaternion(q, new Matrix3x3());
    }

    public static Matrix3x3 createScale(Vector3 scale, Matrix3x3 result) {
        result.x.set(scale.x, 0, 0);
        result.y.set(0, scale.y, 0);
        result.z.set(0, 0, scale.z);
        return result;
    }

    public static Matrix3x3 createFromAxisAngle(Vector3 axis, float angle, Matrix3x3 result) {
        float xx = axis.x * axis.x;
        float yy = axis.y * axis.y;
        float zz = axis.z * axis.z;
        float xy = axis.x * axis.y;
        float xz = axis.x * axis.z;
        float yz = axis.y * axis.z;
        float sinAngle = (float) StrictMath.sin(angle);
        float oneMinusCosAngle = 1 - (float) StrictMath.cos(angle);
        result.x.set(1 + oneMinusCosAngle * (xx - 1), axis.z * sinAngle + oneMinusCosAngle * xy, -axis.y * sinAngle + oneMinusCosAngle * xz);
        result.y.set(-axis.z * sinAngle + oneMinusCosAngle * xy, 1 + oneMinusCosAngle * (yy - 1), axis.x * sinAngle + oneMinusCosAngle * yz);
        result.z.set(axis.y * sinAngle + oneMinusCosAngle * xz, -axis.x * sinAngle + oneMinusCosAngle * yz, 1 + oneMinusCosAngle * (zz - 1));
        return result;
    }

    /** Creates the skew symmetric matrix M such that a * M = a x v... matching bepu's CreateCrossProduct. */
    public static Matrix3x3 createCrossProduct(Vector3 v, Matrix3x3 result) {
        result.x.set(0, -v.z, v.y);
        result.y.set(v.z, 0, -v.x);
        result.z.set(-v.y, v.x, 0);
        return result;
    }

    @Override
    public String toString() {
        return "{" + x + ", " + y + ", " + z + "}";
    }
}
