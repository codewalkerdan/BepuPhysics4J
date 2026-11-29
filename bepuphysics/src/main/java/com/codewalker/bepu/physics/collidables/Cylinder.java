package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Cylinder shape whose axis is the local Y axis. Port of BepuPhysics.Collidables.Cylinder. */
public final class Cylinder implements IConvexShape {
    public static final int ID = 4;
    public float radius;
    public float halfLength;

    public Cylinder(float radius, float length) {
        this.radius = radius;
        this.halfLength = length * 0.5f;
    }

    public float getLength() {
        return halfLength * 2;
    }

    public void setLength(float length) {
        halfLength = length * 0.5f;
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Cylinder copy() {
        return new Cylinder(radius, halfLength * 2);
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Vector3 y = Quaternion.transformUnitY(orientation, new Vector3());
        max.set(
                Math.abs(halfLength * y.x) + (float) Math.sqrt(Math.max(0, 1 - y.x * y.x)) * radius,
                Math.abs(halfLength * y.y) + (float) Math.sqrt(Math.max(0, 1 - y.y * y.y)) * radius,
                Math.abs(halfLength * y.z) + (float) Math.sqrt(Math.max(0, 1 - y.z * y.z)) * radius);
        min.negate(max);
    }

    @Override
    public float maximumRadius() {
        return (float) Math.sqrt(halfLength * halfLength + radius * radius);
    }

    @Override
    public float maximumAngularExpansion() {
        return maximumRadius() - Math.min(halfLength, radius);
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        float diagValue = inertia.inverseMass / ((4 * .0833333333f) * halfLength * halfLength + .25f * radius * radius);
        inertia.inverseInertiaTensor.set(diagValue, 0, 2f * inertia.inverseMass / (radius * radius), 0, 0, diagValue);
        return inertia;
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation);
        Vector3 o = Matrix3x3.transformTranspose(new Vector3().sub(origin, pose.position), orientation, new Vector3());
        Vector3 d = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        float inverseDLength = 1f / d.length();
        d.scale(inverseDLength);
        // Move the origin up to the earliest possible impact time to avoid precision issues with distant origins.
        float tOffset = Math.max(0, -Vector3.dot(o, d) - (halfLength + radius));
        o.addScaled(d, tOffset);
        float a = d.x * d.x + d.z * d.z;
        float b = o.x * d.x + o.z * d.z;
        float radiusSquared = radius * radius;
        float c = o.x * o.x + o.z * o.z - radiusSquared;
        if (b > 0 && c > 0)
            return false; // Outside the infinite cylinder and pointing away.
        float discY;
        if (a > 1e-8f) {
            float discriminant = b * b - a * c;
            if (discriminant < 0)
                return false;
            float t = (-b - (float) Math.sqrt(discriminant)) / a;
            t = Math.max(t, -tOffset);
            float hitY = o.y + d.y * t;
            if (hitY < -halfLength) {
                discY = -halfLength;
            } else if (hitY > halfLength) {
                discY = halfLength;
            } else {
                hit.normal.set((o.x + d.x * t) / radius, 0, (o.z + d.z * t) / radius);
                Matrix3x3.transform(hit.normal, orientation, hit.normal);
                hit.t = (t + tOffset) * inverseDLength;
                return true;
            }
        } else {
            // Parallel to the axis: the ray can only hit a disc. Pick the disc nearest to the origin's side (float.MinMagnitude).
            float candidate = d.y > 0 ? -halfLength : halfLength;
            discY = Math.abs(candidate) < Math.abs(o.y) ? candidate : (Math.abs(candidate) > Math.abs(o.y) ? o.y : Math.min(candidate, o.y));
        }
        if (Math.abs(o.y) > halfLength && o.y * d.y >= 0)
            return false;
        float t = (discY - o.y) / d.y;
        float hx = o.x + d.x * t, hz = o.z + d.z * t;
        if (hx * hx + hz * hz > radiusSquared)
            return false;
        hit.t = (t + tOffset) * inverseDLength;
        if (d.y < 0)
            hit.normal.set(orientation.y);
        else
            hit.normal.set(orientation.y).negate();
        return true;
    }

    @Override
    public String toString() {
        return "Cylinder(radius " + radius + ", length " + halfLength * 2 + ")";
    }
}
