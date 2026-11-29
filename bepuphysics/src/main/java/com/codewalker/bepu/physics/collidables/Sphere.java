package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Sphere shape. Port of BepuPhysics.Collidables.Sphere. */
public final class Sphere implements IConvexShape {
    public static final int ID = 0;
    public float radius;

    public Sphere(float radius) {
        this.radius = radius;
    }

    @Override
    public int typeId() {
        return ID;
    }

    @Override
    public Sphere copy() {
        return new Sphere(radius);
    }

    @Override
    public void computeBounds(Quaternion orientation, Vector3 min, Vector3 max) {
        min.set(-radius);
        max.set(radius);
    }

    @Override
    public float maximumRadius() {
        return radius;
    }

    @Override
    public float maximumAngularExpansion() {
        return 0;
    }

    @Override
    public BodyInertia computeInertia(float mass) {
        BodyInertia inertia = new BodyInertia();
        inertia.inverseMass = 1f / mass;
        float v = inertia.inverseMass / ((2f / 5f) * radius * radius);
        inertia.inverseInertiaTensor.set(v, 0, v, 0, 0, v);
        return inertia;
    }

    @Override
    public boolean rayTest(RigidPose pose, Vector3 origin, Vector3 direction, RayHit hit) {
        float inverseDLength = 1f / direction.length();
        float dx = direction.x * inverseDLength, dy = direction.y * inverseDLength, dz = direction.z * inverseDLength;
        float ox = origin.x - pose.position.x, oy = origin.y - pose.position.y, oz = origin.z - pose.position.z;
        float tOffset = -(ox * dx + oy * dy + oz * dz) - radius;
        if (tOffset < 0)
            tOffset = 0;
        ox += dx * tOffset;
        oy += dy * tOffset;
        oz += dz * tOffset;
        float b = ox * dx + oy * dy + oz * dz;
        float c = ox * ox + oy * oy + oz * oz - radius * radius;
        if (b > 0 && c > 0)
            return false;
        float discriminant = b * b - c;
        if (discriminant < 0)
            return false;
        float t = -b - (float) Math.sqrt(discriminant);
        if (t < -tOffset)
            t = -tOffset;
        float inverseRadius = 1f / radius;
        hit.normal.set((ox + dx * t) * inverseRadius, (oy + dy * t) * inverseRadius, (oz + dz * t) * inverseRadius);
        hit.t = (t + tOffset) * inverseDLength;
        return true;
    }

    @Override
    public String toString() {
        return "Sphere(" + radius + ")";
    }
}
