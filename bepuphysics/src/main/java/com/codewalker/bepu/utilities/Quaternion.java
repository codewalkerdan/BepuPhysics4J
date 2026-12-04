package com.codewalker.bepu.utilities;

/**
 * Mutable quaternion mirroring {@code System.Numerics.Quaternion} plus the helpers in BepuUtilities' {@code QuaternionEx}.
 * <p>
 * Convention (same as bepu): {@code concatenate(a, b)} produces a rotation that applies {@code a} first, then {@code b}.
 * All static helpers are safe when the result aliases an input.
 */
public final class Quaternion {
    public float x, y, z, w;

    public Quaternion() {
    }

    public Quaternion(float x, float y, float z, float w) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.w = w;
    }

    public Quaternion(Quaternion q) {
        set(q);
    }

    public static Quaternion identity() {
        return new Quaternion(0, 0, 0, 1);
    }

    public Quaternion copy() {
        return new Quaternion(x, y, z, w);
    }

    public Quaternion set(float x, float y, float z, float w) {
        this.x = x;
        this.y = y;
        this.z = z;
        this.w = w;
        return this;
    }

    public Quaternion set(Quaternion q) {
        this.x = q.x;
        this.y = q.y;
        this.z = q.z;
        this.w = q.w;
        return this;
    }

    public Quaternion setIdentity() {
        return set(0, 0, 0, 1);
    }

    public float lengthSquared() {
        return x * x + y * y + z * z + w * w;
    }

    public float length() {
        return (float) Math.sqrt(lengthSquared());
    }

    public Quaternion normalize() {
        float inv = (float) (1.0 / Math.sqrt(lengthSquared()));
        x *= inv;
        y *= inv;
        z *= inv;
        w *= inv;
        return this;
    }

    public static float dot(Quaternion a, Quaternion b) {
        return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    }

    /** result = rotation a followed by rotation b. */
    public static Quaternion concatenate(Quaternion a, Quaternion b, Quaternion result) {
        float rx = a.w * b.x + a.x * b.w + a.z * b.y - a.y * b.z;
        float ry = a.w * b.y + a.y * b.w + a.x * b.z - a.z * b.x;
        float rz = a.w * b.z + a.z * b.w + a.y * b.x - a.x * b.y;
        float rw = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
        return result.set(rx, ry, rz, rw);
    }

    public static Quaternion concatenate(Quaternion a, Quaternion b) {
        return concatenate(a, b, new Quaternion());
    }

    public static Quaternion conjugate(Quaternion q, Quaternion result) {
        return result.set(-q.x, -q.y, -q.z, q.w);
    }

    public Quaternion conjugate() {
        return conjugate(this, this);
    }

    public static Quaternion inverse(Quaternion q, Quaternion result) {
        // Matches bepu's QuaternionEx.Inverse.
        float n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        return result.set(-q.x * n, -q.y * n, -q.z * n, q.w * n);
    }

    public static Quaternion negate(Quaternion q, Quaternion result) {
        return result.set(-q.x, -q.y, -q.z, -q.w);
    }

    /** Rotates v by the quaternion, storing in result. Safe if result == v. */
    public static Vector3 transform(Vector3 v, Quaternion rotation, Vector3 result) {
        float x2 = rotation.x + rotation.x;
        float y2 = rotation.y + rotation.y;
        float z2 = rotation.z + rotation.z;
        float xx2 = rotation.x * x2;
        float xy2 = rotation.x * y2;
        float xz2 = rotation.x * z2;
        float yy2 = rotation.y * y2;
        float yz2 = rotation.y * z2;
        float zz2 = rotation.z * z2;
        float wx2 = rotation.w * x2;
        float wy2 = rotation.w * y2;
        float wz2 = rotation.w * z2;
        float rx = v.x * (1f - yy2 - zz2) + v.y * (xy2 - wz2) + v.z * (xz2 + wy2);
        float ry = v.x * (xy2 + wz2) + v.y * (1f - xx2 - zz2) + v.z * (yz2 - wx2);
        float rz = v.x * (xz2 - wy2) + v.y * (yz2 + wx2) + v.z * (1f - xx2 - yy2);
        return result.set(rx, ry, rz);
    }

    public static Vector3 transform(Vector3 v, Quaternion rotation) {
        return transform(v, rotation, new Vector3());
    }

    /** Rotates v by the conjugate of the rotation. */
    public static Vector3 transformByConjugate(Vector3 v, Quaternion rotation, Vector3 result) {
        float qx = -rotation.x, qy = -rotation.y, qz = -rotation.z, qw = rotation.w;
        float x2 = qx + qx;
        float y2 = qy + qy;
        float z2 = qz + qz;
        float xx2 = qx * x2;
        float xy2 = qx * y2;
        float xz2 = qx * z2;
        float yy2 = qy * y2;
        float yz2 = qy * z2;
        float zz2 = qz * z2;
        float wx2 = qw * x2;
        float wy2 = qw * y2;
        float wz2 = qw * z2;
        float rx = v.x * (1f - yy2 - zz2) + v.y * (xy2 - wz2) + v.z * (xz2 + wy2);
        float ry = v.x * (xy2 + wz2) + v.y * (1f - xx2 - zz2) + v.z * (yz2 - wx2);
        float rz = v.x * (xz2 - wy2) + v.y * (yz2 + wx2) + v.z * (1f - xx2 - yy2);
        return result.set(rx, ry, rz);
    }

    public static Vector3 transformUnitX(Quaternion rotation, Vector3 result) {
        float y2 = rotation.y + rotation.y;
        float z2 = rotation.z + rotation.z;
        float xy2 = rotation.x * y2;
        float xz2 = rotation.x * z2;
        float yy2 = rotation.y * y2;
        float zz2 = rotation.z * z2;
        float wy2 = rotation.w * y2;
        float wz2 = rotation.w * z2;
        return result.set(1f - yy2 - zz2, xy2 + wz2, xz2 - wy2);
    }

    public static Vector3 transformUnitY(Quaternion rotation, Vector3 result) {
        float x2 = rotation.x + rotation.x;
        float y2 = rotation.y + rotation.y;
        float z2 = rotation.z + rotation.z;
        float xx2 = rotation.x * x2;
        float xy2 = rotation.x * y2;
        float yz2 = rotation.y * z2;
        float zz2 = rotation.z * z2;
        float wx2 = rotation.w * x2;
        float wz2 = rotation.w * z2;
        return result.set(xy2 - wz2, 1f - xx2 - zz2, yz2 + wx2);
    }

    public static Vector3 transformUnitZ(Quaternion rotation, Vector3 result) {
        float x2 = rotation.x + rotation.x;
        float y2 = rotation.y + rotation.y;
        float z2 = rotation.z + rotation.z;
        float xx2 = rotation.x * x2;
        float xz2 = rotation.x * z2;
        float yy2 = rotation.y * y2;
        float yz2 = rotation.y * z2;
        float wx2 = rotation.w * x2;
        float wy2 = rotation.w * y2;
        return result.set(xz2 + wy2, yz2 - wx2, 1f - xx2 - yy2);
    }

    public static Quaternion createFromAxisAngle(Vector3 axis, float angle, Quaternion result) {
        double halfAngle = angle * 0.5;
        double s = StrictMath.sin(halfAngle);
        return result.set((float) (axis.x * s), (float) (axis.y * s), (float) (axis.z * s), (float) StrictMath.cos(halfAngle));
    }

    public static Quaternion createFromAxisAngle(Vector3 axis, float angle) {
        return createFromAxisAngle(axis, angle, new Quaternion());
    }

    public static Quaternion createFromYawPitchRoll(float yaw, float pitch, float roll, Quaternion q) {
        double halfRoll = roll * 0.5;
        double halfPitch = pitch * 0.5;
        double halfYaw = yaw * 0.5;
        double sinRoll = StrictMath.sin(halfRoll);
        double sinPitch = StrictMath.sin(halfPitch);
        double sinYaw = StrictMath.sin(halfYaw);
        double cosRoll = StrictMath.cos(halfRoll);
        double cosPitch = StrictMath.cos(halfPitch);
        double cosYaw = StrictMath.cos(halfYaw);
        double cosYawCosPitch = cosYaw * cosPitch;
        double cosYawSinPitch = cosYaw * sinPitch;
        double sinYawCosPitch = sinYaw * cosPitch;
        double sinYawSinPitch = sinYaw * sinPitch;
        return q.set(
                (float) (cosYawSinPitch * cosRoll + sinYawCosPitch * sinRoll),
                (float) (sinYawCosPitch * cosRoll - cosYawSinPitch * sinRoll),
                (float) (cosYawCosPitch * sinRoll - sinYawSinPitch * cosRoll),
                (float) (cosYawCosPitch * cosRoll + sinYawSinPitch * sinRoll));
    }

    public static Quaternion createFromRotationMatrix(Matrix3x3 r, Quaternion q) {
        float t;
        float qx, qy, qz, qw;
        if (r.z.z < 0) {
            if (r.x.x > r.y.y) {
                t = 1 + r.x.x - r.y.y - r.z.z;
                qx = t;
                qy = r.x.y + r.y.x;
                qz = r.z.x + r.x.z;
                qw = r.y.z - r.z.y;
            } else {
                t = 1 - r.x.x + r.y.y - r.z.z;
                qx = r.x.y + r.y.x;
                qy = t;
                qz = r.y.z + r.z.y;
                qw = r.z.x - r.x.z;
            }
        } else {
            if (r.x.x < -r.y.y) {
                t = 1 - r.x.x - r.y.y + r.z.z;
                qx = r.z.x + r.x.z;
                qy = r.y.z + r.z.y;
                qz = t;
                qw = r.x.y - r.y.x;
            } else {
                t = 1 + r.x.x + r.y.y + r.z.z;
                qx = r.y.z - r.z.y;
                qy = r.z.x - r.x.z;
                qz = r.x.y - r.y.x;
                qw = t;
            }
        }
        float s = 0.5f / (float) Math.sqrt(t);
        return q.set(qx * s, qy * s, qz * s, qw * s);
    }

    public static Quaternion slerp(Quaternion start, Quaternion end, float amount, Quaternion result) {
        double cosHalfTheta = start.w * end.w + start.x * end.x + start.y * end.y + start.z * end.z;
        float ex = end.x, ey = end.y, ez = end.z, ew = end.w;
        if (cosHalfTheta < 0) {
            ex = -ex;
            ey = -ey;
            ez = -ez;
            ew = -ew;
            cosHalfTheta = -cosHalfTheta;
        }
        if (cosHalfTheta > (1.0 - 1e-12)) {
            return result.set(start);
        }
        double halfTheta = StrictMath.acos(cosHalfTheta);
        double sinHalfTheta = Math.sqrt(1.0 - cosHalfTheta * cosHalfTheta);
        double aFraction = StrictMath.sin((1 - amount) * halfTheta) / sinHalfTheta;
        double bFraction = StrictMath.sin(amount * halfTheta) / sinHalfTheta;
        return result.set(
                (float) (start.x * aFraction + ex * bFraction),
                (float) (start.y * aFraction + ey * bFraction),
                (float) (start.z * aFraction + ez * bFraction),
                (float) (start.w * aFraction + ew * bFraction));
    }

    public static float getAngleFromQuaternion(Quaternion q) {
        float qw = Math.abs(q.w);
        if (qw > 1)
            return 0;
        return 2 * (float) StrictMath.acos(qw);
    }

    /** Writes the axis into {@code axis} and returns the angle. */
    public static float getAxisAngleFromQuaternion(Quaternion q, Vector3 axis) {
        float qw = q.w;
        if (qw > 0) {
            axis.set(q.x, q.y, q.z);
        } else {
            axis.set(-q.x, -q.y, -q.z);
            qw = -qw;
        }
        float lengthSquared = axis.lengthSquared();
        if (lengthSquared > 1e-14f) {
            axis.scale(1f / (float) Math.sqrt(lengthSquared));
            return 2 * (float) StrictMath.acos(MathHelper.clamp(qw, -1, 1));
        } else {
            axis.set(0, 1, 0);
            return 0;
        }
    }

    /**
     * Port of QuaternionWide.GetAxisAngleFromQuaternion, the version bepu's solver uses: the angle comes from
     * {@link MathHelper#acos} (a rational approximation, much cheaper than {@link Math#acos}) and the fallback axis for a
     * near identity rotation is (1, 0, 0). Writes the axis into {@code axis} and returns the angle.
     */
    public static float getAxisAngleFromQuaternionWide(Quaternion q, Vector3 axis) {
        float qw = q.w;
        if (qw < 0) {
            axis.set(-q.x, -q.y, -q.z);
            qw = -qw;
        } else {
            axis.set(q.x, q.y, q.z);
        }
        float axisLength = (float) Math.sqrt(axis.lengthSquared());
        if (axisLength < 1e-14f)
            axis.set(1, 0, 0);
        else
            axis.scale(1f / axisLength);
        return 2 * MathHelper.acos(qw);
    }

    public static Quaternion getQuaternionBetweenNormalizedVectors(Vector3 v1, Vector3 v2, Quaternion q) {
        float dot = Vector3.dot(v1, v2);
        if (dot < -0.9999f) {
            float absX = Math.abs(v1.x);
            float absY = Math.abs(v1.y);
            float absZ = Math.abs(v1.z);
            if (absX < absY && absX < absZ)
                q.set(0, -v1.z, v1.y, 0);
            else if (absY < absZ)
                q.set(-v1.z, 0, v1.x, 0);
            else
                q.set(-v1.y, v1.x, 0, 0);
        } else {
            float ax = v1.y * v2.z - v1.z * v2.y;
            float ay = v1.z * v2.x - v1.x * v2.z;
            float az = v1.x * v2.y - v1.y * v2.x;
            q.set(ax, ay, az, dot + 1);
        }
        return q.normalize();
    }

    /** relative = conjugate(start) * end (bepu concatenation order). */
    public static Quaternion getRelativeRotation(Quaternion start, Quaternion end, Quaternion relative) {
        float sx = -start.x, sy = -start.y, sz = -start.z, sw = start.w;
        float rx = sw * end.x + sx * end.w + sz * end.y - sy * end.z;
        float ry = sw * end.y + sy * end.w + sx * end.z - sz * end.x;
        float rz = sw * end.z + sz * end.w + sy * end.x - sx * end.y;
        float rw = sw * end.w - sx * end.x - sy * end.y - sz * end.z;
        return relative.set(rx, ry, rz, rw);
    }

    /** localRotation = rotation * conjugate(targetBasis) (bepu concatenation order). */
    public static Quaternion getLocalRotation(Quaternion rotation, Quaternion targetBasis, Quaternion localRotation) {
        Quaternion inv = new Quaternion(-targetBasis.x, -targetBasis.y, -targetBasis.z, targetBasis.w);
        return concatenate(rotation, inv, localRotation);
    }

    public boolean isFinite() {
        return Float.isFinite(x) && Float.isFinite(y) && Float.isFinite(z) && Float.isFinite(w);
    }

    @Override
    public boolean equals(Object o) {
        return o instanceof Quaternion q && q.x == x && q.y == y && q.z == z && q.w == w;
    }

    @Override
    public int hashCode() {
        return ((Float.hashCode(x) * 31 + Float.hashCode(y)) * 31 + Float.hashCode(z)) * 31 + Float.hashCode(w);
    }

    @Override
    public String toString() {
        return "{X:" + x + " Y:" + y + " Z:" + z + " W:" + w + "}";
    }
}
