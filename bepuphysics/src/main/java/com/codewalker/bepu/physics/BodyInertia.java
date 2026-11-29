package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.Symmetric3x3;

/** Inverse mass and inverse inertia tensor. Port of BepuPhysics.BodyInertia. */
public final class BodyInertia {
    public final Symmetric3x3 inverseInertiaTensor = new Symmetric3x3();
    public float inverseMass;

    public BodyInertia() {
    }

    public BodyInertia set(BodyInertia other) {
        inverseInertiaTensor.set(other.inverseInertiaTensor);
        inverseMass = other.inverseMass;
        return this;
    }

    public BodyInertia setZero() {
        inverseInertiaTensor.setZero();
        inverseMass = 0;
        return this;
    }

    public BodyInertia copy() {
        return new BodyInertia().set(this);
    }

    /** True if the inertia is all zeroes (kinematic). Matches Bodies.IsKinematic. */
    public boolean isKinematic() {
        Symmetric3x3 t = inverseInertiaTensor;
        return inverseMass == 0 && t.xx == 0 && t.yx == 0 && t.yy == 0 && t.zx == 0 && t.zy == 0 && t.zz == 0;
    }

    /** True if any rotational degree of freedom is locked (some inverse inertia tensor values are zero). */
    public boolean hasLockedInertia() {
        Symmetric3x3 t = inverseInertiaTensor;
        return t.xx == 0 && t.yx == 0 && t.yy == 0 && t.zx == 0 && t.zy == 0 && t.zz == 0;
    }

    @Override
    public String toString() {
        return inverseMass + ", " + inverseInertiaTensor;
    }
}
