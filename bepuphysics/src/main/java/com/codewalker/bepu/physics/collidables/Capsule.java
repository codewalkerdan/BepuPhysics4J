package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.MathHelper;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Capsule shape aligned with the local Y axis. Port of BepuPhysics.Collidables.Capsule. */
public final class Capsule implements IConvexShape {
    public static final int ID = 1;
    public float radius;
    public float halfLength;

    public Capsule(float radius, float length) {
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
    public Capsule copy() {
        return new Capsule(radius, halfLength * 2);
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        Quaternion.transformUnitY(orientation, max);
        max.scale(halfLength).abs().add(radius, radius, radius);
        min.negate(max);
    }

    @Override
    public float maximumRadius() {
        return halfLength + radius;
    }

    @Override
    public float maximumAngularExpansion() {
        return halfLength;
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        float r2 = radius * radius;
        float h2 = halfLength * halfLength;
        float cylinderVolume = 2 * halfLength * r2 * MathHelper.PI;
        float sphereVolume = (4f / 3f) * r2 * radius * MathHelper.PI;
        float inverseTotal = 1f / (cylinderVolume + sphereVolume);
        cylinderVolume *= inverseTotal;
        sphereVolume *= inverseTotal;
        float xx = inertia.inverseMass / (
                cylinderVolume * ((3f / 12f) * r2 + (4f / 12f) * h2) +
                        sphereVolume * ((2f / 5f) * r2 + (6f / 8f) * radius * halfLength + h2));
        float yy = inertia.inverseMass / (cylinderVolume * (1f / 2f) * r2 + sphereVolume * (2f / 5f) * r2);
        inertia.inverseInertiaTensor.set(xx, 0, yy, 0, 0, xx);
        return inertia;
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        Matrix3x3 orientation = Matrix3x3.createFromQuaternion(pose.orientation);
        Vector3 o = new Vector3().sub(origin, pose.position);
        Matrix3x3.transformTranspose(o, orientation, o);
        Vector3 d = Matrix3x3.transformTranspose(direction, orientation, new Vector3());
        float inverseDLength = 1f / d.length();
        d.scale(inverseDLength);
        float tOffset = -Vector3.dot(o, d) - (halfLength + radius);
        tOffset = Math.max(0, tOffset);
        o.addScaled(d, tOffset);
        float a = d.x * d.x + d.z * d.z;
        float b = o.x * d.x + o.z * d.z;
        float radiusSquared = radius * radius;
        float c = o.x * o.x + o.z * o.z - radiusSquared;
        if (b > 0 && c > 0)
            return false;
        float sphereY;
        if (a > 1e-8f) {
            float discriminant = b * b - a * c;
            if (discriminant < 0)
                return false;
            float t = (-b - (float) Math.sqrt(discriminant)) / a;
            if (t < -tOffset)
                t = -tOffset;
            float hx = o.x + d.x * t, hy = o.y + d.y * t, hz = o.z + d.z * t;
            if (hy < -halfLength) {
                sphereY = -halfLength;
            } else if (hy > halfLength) {
                sphereY = halfLength;
            } else {
                hit.normal.set(hx / radius, 0, hz / radius);
                Matrix3x3.transform(hit.normal, orientation, hit.normal);
                hit.t = (t + tOffset) * inverseDLength;
                return true;
            }
        } else {
            sphereY = d.y > 0 ?
                    Math.max(Math.min(halfLength, o.y), -halfLength) :
                    Math.min(Math.max(-halfLength, o.y), halfLength);
        }
        Vector3 os = new Vector3(o.x, o.y - sphereY, o.z);
        float capB = Vector3.dot(os, d);
        float capC = Vector3.dot(os, os) - radiusSquared;
        if (capB > 0 && capC > 0)
            return false;
        float capDiscriminant = capB * capB - capC;
        if (capDiscriminant < 0)
            return false;
        float t = -capB - (float) Math.sqrt(capDiscriminant);
        t = Math.max(t, -tOffset);
        hit.normal.set((os.x + d.x * t) / radius, (os.y + d.y * t) / radius, (os.z + d.z * t) / radius);
        hit.t = (t + tOffset) * inverseDLength;
        Matrix3x3.transform(hit.normal, orientation, hit.normal);
        return true;
    }

    @Override
    public String toString() {
        return "Capsule(r=" + radius + ", halfLength=" + halfLength + ")";
    }
}
