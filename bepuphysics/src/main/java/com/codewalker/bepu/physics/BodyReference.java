package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/**
 * Convenience accessor for a body's properties. Port of BepuPhysics.BodyReference.
 * Accessors return the live objects stored in the body set; mutating them mutates the body.
 * The returned objects belong to a memory slot, so do not hold onto them across adds/removes.
 */
public final class BodyReference {
    public final BodyHandle handle;
    public final Bodies bodies;

    public BodyReference(BodyHandle handle, Bodies bodies) {
        this.handle = handle;
        this.bodies = bodies;
    }

    public boolean exists() {
        return bodies.bodyExists(handle);
    }

    private BodySet set() {
        return bodies.sets[bodies.handleToSetIndex[handle.value()]];
    }

    private int index() {
        return bodies.handleToIndex[handle.value()];
    }

    public boolean isAwake() {
        return bodies.handleToSetIndex[handle.value()] == 0;
    }

    /**
     * Wakes the body's island, or forces the island containing this active body to sleep.
     * Port of the BodyReference.Awake setter.
     */
    public void setAwake(boolean awake) {
        if (isAwake()) {
            if (!awake)
                bodies.sleeper.sleep(index());
        } else if (awake) {
            bodies.awakener.awakenBody(handle.value());
        }
    }

    public RigidPose getPose() {
        return set().poses[index()];
    }

    public BodyVelocity getVelocity() {
        return set().velocities[index()];
    }

    public BodyInertia getLocalInertia() {
        return set().localInertias[index()];
    }

    public BodyActivity getActivity() {
        return set().activity[index()];
    }

    public Collidable getCollidable() {
        return set().collidables[index()];
    }

    /** Interleaved [constraintHandle, bodyIndexInConstraint] pairs. */
    public IntList getConstraints() {
        return set().constraints[index()];
    }

    public boolean isKinematic() {
        return Bodies.isKinematic(getLocalInertia());
    }

    public void setLocalInertia(BodyInertia inertia) {
        BodyDescription description = getDescription();
        description.localInertia.set(inertia);
        bodies.applyDescription(handle, description);
    }

    public BodyDescription getDescription() {
        BodySet set = set();
        int i = index();
        BodyDescription description = new BodyDescription();
        description.pose.set(set.poses[i]);
        description.velocity.set(set.velocities[i]);
        description.localInertia.set(set.localInertias[i]);
        Collidable c = set.collidables[i];
        description.collidable = new com.codewalker.bepu.physics.collidables.CollidableDescription(c.shape, c.minimumSpeculativeMargin, c.maximumSpeculativeMargin, c.continuity);
        description.activity = new BodyActivityDescription(set.activity[i].sleepThreshold, set.activity[i].minimumTimestepsUnderThreshold);
        return description;
    }

    /** Updates the broad phase bounds to match the current pose. Call after teleporting a body. */
    public void updateBounds() {
        bodies.updateBounds(handle);
    }

    /** Applies an impulse at a world space offset from the body's center of mass. */
    public void applyImpulse(Vector3 impulse, Vector3 impulseOffset) {
        BodySet set = set();
        int i = index();
        applyImpulse(impulse, impulseOffset, set.localInertias[i], set.poses[i], set.velocities[i]);
    }

    public static void applyImpulse(Vector3 impulse, Vector3 impulseOffset, BodyInertia localInertia, RigidPose pose, BodyVelocity velocity) {
        com.codewalker.bepu.utilities.Symmetric3x3 inverseInertiaTensor = new com.codewalker.bepu.utilities.Symmetric3x3();
        PoseIntegration.rotateInverseInertia(localInertia.inverseInertiaTensor, pose.orientation, inverseInertiaTensor);
        applyImpulse(impulse, impulseOffset, inverseInertiaTensor, localInertia.inverseMass, velocity);
    }

    public static void applyImpulse(Vector3 impulse, Vector3 impulseOffset, com.codewalker.bepu.utilities.Symmetric3x3 inverseInertiaTensor, float inverseMass, BodyVelocity velocity) {
        Vector3 angularImpulse = new Vector3().cross(impulseOffset, impulse);
        Vector3 angularVelocityChange = com.codewalker.bepu.utilities.Symmetric3x3.transform(angularImpulse, inverseInertiaTensor, angularImpulse);
        velocity.angular.add(angularVelocityChange);
        velocity.linear.addScaled(impulse, inverseMass);
    }

    public void applyLinearImpulse(Vector3 impulse) {
        BodySet set = set();
        int i = index();
        set.velocities[i].linear.addScaled(impulse, set.localInertias[i].inverseMass);
    }

    public void applyAngularImpulse(Vector3 angularImpulse) {
        BodySet set = set();
        int i = index();
        com.codewalker.bepu.utilities.Symmetric3x3 inverseInertiaTensor = new com.codewalker.bepu.utilities.Symmetric3x3();
        PoseIntegration.rotateInverseInertia(set.localInertias[i].inverseInertiaTensor, set.poses[i].orientation, inverseInertiaTensor);
        Vector3 change = com.codewalker.bepu.utilities.Symmetric3x3.transform(angularImpulse, inverseInertiaTensor, new Vector3());
        set.velocities[i].angular.add(change);
    }

    @Override
    public String toString() {
        return "Body " + handle;
    }
}
