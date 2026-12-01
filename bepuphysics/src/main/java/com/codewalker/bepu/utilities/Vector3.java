package com.codewalker.bepu.utilities;

/**
 * Mutable 3 component float vector mirroring the semantics of {@code System.Numerics.Vector3}.
 * <p>
 * C# structs have value semantics; this class does not. Methods named like {@code add(a, b)} write the
 * result into {@code this} and return {@code this}. All operations are safe when an argument aliases {@code this}.
 * When porting code that copies a struct ({@code var x = y;}), use {@link #copy()} or {@link #set(Vector3)}.
 */
public final class Vector3 {
    public float x, y, z;

    public Vector3() {
    }

    public Vector3(float value) {
        this.x = value;
        this.y = value;
        this.z = value;
    }

    public Vector3(float x, float y, float z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public Vector3(Vector3 other) {
        this.x = other.x;
        this.y = other.y;
        this.z = other.z;
    }

    public static Vector3 zero() {
        return new Vector3();
    }

    public static Vector3 unitX() {
        return new Vector3(1, 0, 0);
    }

    public static Vector3 unitY() {
        return new Vector3(0, 1, 0);
    }

    public static Vector3 unitZ() {
        return new Vector3(0, 0, 1);
    }

    public Vector3 copy() {
        return new Vector3(x, y, z);
    }

    public Vector3 set(float x, float y, float z) {
        this.x = x;
        this.y = y;
        this.z = z;
        return this;
    }

    public Vector3 set(float value) {
        this.x = value;
        this.y = value;
        this.z = value;
        return this;
    }

    public Vector3 set(Vector3 v) {
        this.x = v.x;
        this.y = v.y;
        this.z = v.z;
        return this;
    }

    public Vector3 setZero() {
        x = 0;
        y = 0;
        z = 0;
        return this;
    }

    public float get(int index) {
        return switch (index) {
            case 0 -> x;
            case 1 -> y;
            case 2 -> z;
            default -> throw new IndexOutOfBoundsException(index);
        };
    }

    public void set(int index, float value) {
        switch (index) {
            case 0 -> x = value;
            case 1 -> y = value;
            case 2 -> z = value;
            default -> throw new IndexOutOfBoundsException(index);
        }
    }

    public Vector3 add(Vector3 v) {
        x += v.x;
        y += v.y;
        z += v.z;
        return this;
    }

    public Vector3 add(Vector3 a, Vector3 b) {
        x = a.x + b.x;
        y = a.y + b.y;
        z = a.z + b.z;
        return this;
    }

    public Vector3 add(float ax, float ay, float az) {
        x += ax;
        y += ay;
        z += az;
        return this;
    }

    public Vector3 sub(Vector3 v) {
        x -= v.x;
        y -= v.y;
        z -= v.z;
        return this;
    }

    public Vector3 sub(Vector3 a, Vector3 b) {
        x = a.x - b.x;
        y = a.y - b.y;
        z = a.z - b.z;
        return this;
    }

    public Vector3 scale(float s) {
        x *= s;
        y *= s;
        z *= s;
        return this;
    }

    public Vector3 scale(Vector3 v, float s) {
        x = v.x * s;
        y = v.y * s;
        z = v.z * s;
        return this;
    }

    /** Component-wise multiplication. */
    public Vector3 mul(Vector3 v) {
        x *= v.x;
        y *= v.y;
        z *= v.z;
        return this;
    }

    public Vector3 mul(Vector3 a, Vector3 b) {
        x = a.x * b.x;
        y = a.y * b.y;
        z = a.z * b.z;
        return this;
    }

    /** this += v * s */
    public Vector3 addScaled(Vector3 v, float s) {
        x += v.x * s;
        y += v.y * s;
        z += v.z * s;
        return this;
    }

    /** this = a + b * s */
    public Vector3 addScaled(Vector3 a, Vector3 b, float s) {
        x = a.x + b.x * s;
        y = a.y + b.y * s;
        z = a.z + b.z * s;
        return this;
    }

    public Vector3 negate() {
        x = -x;
        y = -y;
        z = -z;
        return this;
    }

    public Vector3 negate(Vector3 v) {
        x = -v.x;
        y = -v.y;
        z = -v.z;
        return this;
    }

    public Vector3 abs() {
        x = Math.abs(x);
        y = Math.abs(y);
        z = Math.abs(z);
        return this;
    }

    public Vector3 abs(Vector3 v) {
        x = Math.abs(v.x);
        y = Math.abs(v.y);
        z = Math.abs(v.z);
        return this;
    }

    /** this = a x b. Safe if a or b alias this. */
    public Vector3 cross(Vector3 a, Vector3 b) {
        float rx = a.y * b.z - a.z * b.y;
        float ry = a.z * b.x - a.x * b.z;
        float rz = a.x * b.y - a.y * b.x;
        x = rx;
        y = ry;
        z = rz;
        return this;
    }

    public Vector3 min(Vector3 a, Vector3 b) {
        x = Math.min(a.x, b.x);
        y = Math.min(a.y, b.y);
        z = Math.min(a.z, b.z);
        return this;
    }

    public Vector3 max(Vector3 a, Vector3 b) {
        x = Math.max(a.x, b.x);
        y = Math.max(a.y, b.y);
        z = Math.max(a.z, b.z);
        return this;
    }

    public Vector3 min(Vector3 v) {
        return min(this, v);
    }

    public Vector3 max(Vector3 v) {
        return max(this, v);
    }

    /** Writes x, y, z to {@code array[offset..offset + 2]}. */
    public void toArray(float[] array, int offset) {
        array[offset] = x;
        array[offset + 1] = y;
        array[offset + 2] = z;
    }

    public Vector3 lerp(Vector3 a, Vector3 b, float t) {
        x = a.x + (b.x - a.x) * t;
        y = a.y + (b.y - a.y) * t;
        z = a.z + (b.z - a.z) * t;
        return this;
    }

    public float lengthSquared() {
        return x * x + y * y + z * z;
    }

    public float length() {
        return (float) Math.sqrt(x * x + y * y + z * z);
    }

    public Vector3 normalize() {
        float inv = 1f / length();
        x *= inv;
        y *= inv;
        z *= inv;
        return this;
    }

    public Vector3 normalize(Vector3 v) {
        return set(v).normalize();
    }

    public static float dot(Vector3 a, Vector3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    public static float distance(Vector3 a, Vector3 b) {
        return (float) Math.sqrt(distanceSquared(a, b));
    }

    public static float distanceSquared(Vector3 a, Vector3 b) {
        float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        return dx * dx + dy * dy + dz * dz;
    }

    public float dot(Vector3 v) {
        return x * v.x + y * v.y + z * v.z;
    }

    /** Smallest component. */
    public float minComponent() {
        return Math.min(x, Math.min(y, z));
    }

    /** Largest component. */
    public float maxComponent() {
        return Math.max(x, Math.max(y, z));
    }

    public boolean isFinite() {
        return Float.isFinite(x) && Float.isFinite(y) && Float.isFinite(z);
    }

    public boolean epsilonEquals(Vector3 v, float epsilon) {
        return Math.abs(x - v.x) <= epsilon && Math.abs(y - v.y) <= epsilon && Math.abs(z - v.z) <= epsilon;
    }

    @Override
    public boolean equals(Object o) {
        return o instanceof Vector3 v && v.x == x && v.y == y && v.z == z;
    }

    @Override
    public int hashCode() {
        return (Float.hashCode(x) * 31 + Float.hashCode(y)) * 31 + Float.hashCode(z);
    }

    @Override
    public String toString() {
        return "<" + x + ", " + y + ", " + z + ">";
    }
}
