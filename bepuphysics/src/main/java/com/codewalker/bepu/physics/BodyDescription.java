package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Shapes;

/** Describes a body to add to the simulation. Port of BepuPhysics.BodyDescription. */
public final class BodyDescription {
    public final RigidPose pose = new RigidPose();
    public final BodyVelocity velocity = new BodyVelocity();
    public final BodyInertia localInertia = new BodyInertia();
    public CollidableDescription collidable;
    public BodyActivityDescription activity = BodyActivityDescription.defaults();

    public static float getDefaultSpeculativeMargin(IConvexShape shape) {
        float maximumRadius = shape.maximumRadius();
        float minimumRadius = maximumRadius - shape.maximumAngularExpansion();
        return 0.1f * (float) Math.sqrt(maximumRadius * minimumRadius);
    }

    public static BodyActivityDescription getDefaultActivity(IConvexShape shape) {
        float maximumRadius = shape.maximumRadius();
        float minimumRadius = maximumRadius - shape.maximumAngularExpansion();
        return new BodyActivityDescription(minimumRadius * minimumRadius * 0.1f, 32);
    }

    public static BodyDescription createDynamic(RigidPose pose, BodyVelocity velocity, BodyInertia inertia, CollidableDescription collidable, BodyActivityDescription activity) {
        BodyDescription d = new BodyDescription();
        d.pose.set(pose);
        if (velocity != null) d.velocity.set(velocity);
        d.localInertia.set(inertia);
        d.collidable = collidable;
        d.activity = activity;
        return d;
    }

    public static BodyDescription createDynamic(RigidPose pose, BodyInertia inertia, CollidableDescription collidable, BodyActivityDescription activity) {
        return createDynamic(pose, null, inertia, collidable, activity);
    }

    /** Creates a dynamic body description, adding the shape to the shapes set and computing its inertia from the mass. */
    public static BodyDescription createConvexDynamic(RigidPose pose, BodyVelocity velocity, float mass, Shapes shapes, IConvexShape shape) {
        BodyDescription d = new BodyDescription();
        d.pose.set(pose);
        if (velocity != null) d.velocity.set(velocity);
        d.activity = getDefaultActivity(shape);
        d.collidable = new CollidableDescription(shapes.add(shape));
        d.localInertia.set(shape.computeInertia(mass));
        return d;
    }

    public static BodyDescription createConvexDynamic(RigidPose pose, float mass, Shapes shapes, IConvexShape shape) {
        return createConvexDynamic(pose, null, mass, shapes, shape);
    }

    public static BodyDescription createKinematic(RigidPose pose, BodyVelocity velocity, CollidableDescription collidable, BodyActivityDescription activity) {
        BodyDescription d = new BodyDescription();
        d.pose.set(pose);
        if (velocity != null) d.velocity.set(velocity);
        d.collidable = collidable;
        d.activity = activity;
        return d;
    }

    public static BodyDescription createKinematic(RigidPose pose, CollidableDescription collidable, BodyActivityDescription activity) {
        return createKinematic(pose, null, collidable, activity);
    }

    public static BodyDescription createConvexKinematic(RigidPose pose, BodyVelocity velocity, Shapes shapes, IConvexShape shape) {
        BodyDescription d = new BodyDescription();
        d.pose.set(pose);
        if (velocity != null) d.velocity.set(velocity);
        d.activity = getDefaultActivity(shape);
        d.collidable = new CollidableDescription(shapes.add(shape));
        return d;
    }

    public static BodyDescription createConvexKinematic(RigidPose pose, Shapes shapes, IConvexShape shape) {
        return createConvexKinematic(pose, null, shapes, shape);
    }
}
