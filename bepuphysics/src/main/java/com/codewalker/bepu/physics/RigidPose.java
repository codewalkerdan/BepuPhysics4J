package com.codewalker.bepu.physics;

import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Position and orientation of a rigid body. Port of BepuPhysics.RigidPose. */
public final class RigidPose {
    public final Vector3 position = new Vector3();
    public final Quaternion orientation = Quaternion.identity();

    public RigidPose() {
    }

    public RigidPose(Vector3 position) {
        this.position.set(position);
    }

    public RigidPose(Vector3 position, Quaternion orientation) {
        this.position.set(position);
        this.orientation.set(orientation);
    }

    public RigidPose(float x, float y, float z) {
        this.position.set(x, y, z);
    }

    public static RigidPose identity() {
        return new RigidPose();
    }

    public RigidPose set(RigidPose pose) {
        position.set(pose.position);
        orientation.set(pose.orientation);
        return this;
    }

    public RigidPose set(Vector3 position, Quaternion orientation) {
        this.position.set(position);
        this.orientation.set(orientation);
        return this;
    }

    public RigidPose copy() {
        return new RigidPose(position, orientation);
    }

    /** result = rotate(v) + position. */
    public static Vector3 transform(Vector3 v, RigidPose pose, Vector3 result) {
        Quaternion.transform(v, pose.orientation, result);
        return result.add(pose.position);
    }

    /** result = inverse(rotation) * (v - position). */
    public static Vector3 transformByInverse(Vector3 v, RigidPose pose, Vector3 result) {
        result.sub(v, pose.position);
        return Quaternion.transformByConjugate(result, pose.orientation, result);
    }

    public static RigidPose invert(RigidPose pose, RigidPose inverse) {
        Quaternion.conjugate(pose.orientation, inverse.orientation);
        inverse.position.negate(pose.position);
        Quaternion.transform(inverse.position, inverse.orientation, inverse.position);
        return inverse;
    }

    /** result = a then b: orientation = concatenate(a, b), position = rotate(a.position, b) + b.position. */
    public static RigidPose multiply(RigidPose a, RigidPose b, RigidPose result) {
        float px = a.position.x, py = a.position.y, pz = a.position.z;
        Quaternion.concatenate(a.orientation, b.orientation, result.orientation);
        result.position.set(px, py, pz);
        Quaternion.transform(result.position, b.orientation, result.position);
        result.position.add(b.position);
        return result;
    }

    @Override
    public String toString() {
        return position + ", " + orientation;
    }
}
