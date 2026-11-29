package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.Vector3;

/** Linear and angular velocity of a body. Port of BepuPhysics.BodyVelocity. */
public final class BodyVelocity {
    public final Vector3 linear = new Vector3();
    public final Vector3 angular = new Vector3();

    public BodyVelocity() {
    }

    public BodyVelocity(Vector3 linear) {
        this.linear.set(linear);
    }

    public BodyVelocity(Vector3 linear, Vector3 angular) {
        this.linear.set(linear);
        this.angular.set(angular);
    }

    public BodyVelocity set(BodyVelocity v) {
        linear.set(v.linear);
        angular.set(v.angular);
        return this;
    }

    public BodyVelocity setZero() {
        linear.setZero();
        angular.setZero();
        return this;
    }

    @Override
    public String toString() {
        return linear + ", " + angular;
    }
}
