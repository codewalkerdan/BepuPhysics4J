package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Describes a static collidable. Port of BepuPhysics.StaticDescription. */
public final class StaticDescription {
    public final RigidPose pose = new RigidPose();
    public TypedIndex shape;
    public ContinuousDetection continuity = ContinuousDetection.DISCRETE;

    public StaticDescription(RigidPose pose, TypedIndex shape) {
        this(pose, shape, ContinuousDetection.DISCRETE);
    }

    public StaticDescription(RigidPose pose, TypedIndex shape, ContinuousDetection continuity) {
        this.pose.set(pose);
        this.shape = shape;
        this.continuity = continuity;
    }

    public StaticDescription(Vector3 position, TypedIndex shape) {
        this(new RigidPose(position), shape);
    }

    public StaticDescription(Vector3 position, Quaternion orientation, TypedIndex shape) {
        this(new RigidPose(position, orientation), shape);
    }
}
