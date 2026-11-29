package com.codewalker.bepu.utilities;

/** Axis aligned bounding box. Port of BepuUtilities.BoundingBox. */
public final class BoundingBox {
    public final Vector3 min = new Vector3();
    public final Vector3 max = new Vector3();

    public BoundingBox() {
    }

    public BoundingBox(Vector3 min, Vector3 max) {
        this.min.set(min);
        this.max.set(max);
    }

    public BoundingBox set(Vector3 min, Vector3 max) {
        this.min.set(min);
        this.max.set(max);
        return this;
    }

    public BoundingBox set(BoundingBox other) {
        return set(other.min, other.max);
    }

    public static boolean intersects(Vector3 minA, Vector3 maxA, Vector3 minB, Vector3 maxB) {
        return maxA.x >= minB.x && maxA.y >= minB.y && maxA.z >= minB.z
                && maxB.x >= minA.x && maxB.y >= minA.y && maxB.z >= minA.z;
    }

    public static boolean intersects(BoundingBox a, BoundingBox b) {
        return intersects(a.min, a.max, b.min, b.max);
    }

    public boolean contains(Vector3 point) {
        return point.x >= min.x && point.y >= min.y && point.z >= min.z
                && point.x <= max.x && point.y <= max.y && point.z <= max.z;
    }

    public static float computeVolume(BoundingBox box) {
        float x = box.max.x - box.min.x, y = box.max.y - box.min.y, z = box.max.z - box.min.z;
        return x * y * z;
    }

    public static BoundingBox createMerged(BoundingBox a, BoundingBox b, BoundingBox result) {
        result.min.min(a.min, b.min);
        result.max.max(a.max, b.max);
        return result;
    }

    public static ContainmentType contains(BoundingBox a, BoundingBox b) {
        if (a.max.x < b.min.x || a.min.x > b.max.x ||
                a.max.y < b.min.y || a.min.y > b.max.y ||
                a.max.z < b.min.z || a.min.z > b.max.z)
            return ContainmentType.DISJOINT;
        if (a.min.x <= b.min.x && a.max.x >= b.max.x &&
                a.min.y <= b.min.y && a.max.y >= b.max.y &&
                a.min.z <= b.min.z && a.max.z >= b.max.z)
            return ContainmentType.CONTAINS;
        return ContainmentType.INTERSECTS;
    }

    /** Creates the smallest bounding box containing the given points. */
    public static BoundingBox createFromPoints(Vector3[] points, BoundingBox result) {
        if (points.length == 0)
            throw new IllegalArgumentException("Need at least one point.");
        result.min.set(points[0]);
        result.max.set(points[0]);
        for (int i = 1; i < points.length; ++i) {
            result.min.min(points[i]);
            result.max.max(points[i]);
        }
        return result;
    }

    @Override
    public String toString() {
        return "{" + min + ", " + max + "}";
    }
}
