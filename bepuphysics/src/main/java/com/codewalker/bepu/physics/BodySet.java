package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.Arrays;

/**
 * Stores a set of bodies: the active set or a sleeping island. Port of BepuPhysics.BodySet.
 * Element objects are allocated once per slot and reused; moving a body copies values between slots.
 */
public final class BodySet {
    public RigidPose[] poses;
    public BodyVelocity[] velocities;
    public BodyInertia[] localInertias;
    /** World space inertia; updated during integration. */
    public BodyInertia[] worldInertias;
    public BodyActivity[] activity;
    public Collidable[] collidables;
    /** Per body list of constraints, stored as interleaved pairs: [constraintHandle, bodyIndexInConstraint, ...]. */
    public IntList[] constraints;
    public int[] indexToHandle;
    public int count;

    public BodySet(int initialCapacity) {
        poses = new RigidPose[0];
        velocities = new BodyVelocity[0];
        localInertias = new BodyInertia[0];
        worldInertias = new BodyInertia[0];
        activity = new BodyActivity[0];
        collidables = new Collidable[0];
        constraints = new IntList[0];
        indexToHandle = new int[0];
        resize(Math.max(1, initialCapacity));
    }

    public boolean isAllocated() {
        return poses != null;
    }

    public void resize(int capacity) {
        int old = poses.length;
        if (capacity <= old)
            return;
        poses = Arrays.copyOf(poses, capacity);
        velocities = Arrays.copyOf(velocities, capacity);
        localInertias = Arrays.copyOf(localInertias, capacity);
        worldInertias = Arrays.copyOf(worldInertias, capacity);
        activity = Arrays.copyOf(activity, capacity);
        collidables = Arrays.copyOf(collidables, capacity);
        constraints = Arrays.copyOf(constraints, capacity);
        indexToHandle = Arrays.copyOf(indexToHandle, capacity);
        for (int i = old; i < capacity; ++i) {
            poses[i] = new RigidPose();
            velocities[i] = new BodyVelocity();
            localInertias[i] = new BodyInertia();
            worldInertias[i] = new BodyInertia();
            activity[i] = new BodyActivity();
            collidables[i] = new Collidable();
            constraints[i] = new IntList(8);
        }
    }

    int add(BodyDescription description, int handle) {
        if (count == poses.length)
            resize(poses.length * 2);
        int index = count++;
        indexToHandle[index] = handle;
        applyDescriptionByIndex(index, description);
        constraints[index].clear();
        return index;
    }

    /**
     * Appends a copy of the body at {@code sourceIndex} in {@code source} to this set and returns its new index.
     * The body's constraint list object is transferred (the source slot receives this set's empty list), so the source
     * slot must be removed afterwards. Used when moving bodies between the active set and sleeping sets.
     */
    int transferFrom(BodySet source, int sourceIndex) {
        if (count == poses.length)
            resize(poses.length * 2);
        int index = count++;
        poses[index].set(source.poses[sourceIndex]);
        velocities[index].set(source.velocities[sourceIndex]);
        localInertias[index].set(source.localInertias[sourceIndex]);
        worldInertias[index].set(source.worldInertias[sourceIndex]);
        activity[index].set(source.activity[sourceIndex]);
        collidables[index].set(source.collidables[sourceIndex]);
        indexToHandle[index] = source.indexToHandle[sourceIndex];
        IntList list = constraints[index];
        list.clear();
        constraints[index] = source.constraints[sourceIndex];
        source.constraints[sourceIndex] = list;
        return index;
    }

    void applyDescriptionByIndex(int index, BodyDescription description) {
        poses[index].set(description.pose);
        velocities[index].set(description.velocity);
        localInertias[index].set(description.localInertia);
        // World inertia is recomputed during integration; initialize it so queries before the first step are reasonable.
        PoseIntegration.rotateInverseInertia(localInertias[index].inverseInertiaTensor, poses[index].orientation, worldInertias[index].inverseInertiaTensor);
        worldInertias[index].inverseMass = localInertias[index].inverseMass;
        Collidable collidable = collidables[index];
        if (description.collidable != null) {
            collidable.shape = description.collidable.shape();
            collidable.continuity = description.collidable.continuity();
            collidable.minimumSpeculativeMargin = description.collidable.minimumSpeculativeMargin();
            collidable.maximumSpeculativeMargin = description.collidable.maximumSpeculativeMargin();
        } else {
            collidable.shape = com.codewalker.bepu.physics.collidables.TypedIndex.NONE;
            collidable.minimumSpeculativeMargin = 0;
            collidable.maximumSpeculativeMargin = Float.MAX_VALUE;
        }
        collidable.speculativeMargin = 0;
        BodyActivity a = activity[index];
        a.sleepThreshold = description.activity.sleepThreshold();
        a.minimumTimestepsUnderThreshold = description.activity.minimumTimestepCountUnderThreshold();
        a.timestepsUnderThresholdCount = 0;
        a.sleepCandidate = false;
    }

    /**
     * Removes the body at the index by moving the last body into its slot. Returns true if a body was moved;
     * {@code movedHandle[0]} receives the handle of the moved body.
     */
    boolean removeAt(int index, int[] movedHandle) {
        int last = count - 1;
        boolean moved = index < last;
        if (moved) {
            poses[index].set(poses[last]);
            velocities[index].set(velocities[last]);
            localInertias[index].set(localInertias[last]);
            worldInertias[index].set(worldInertias[last]);
            activity[index].set(activity[last]);
            collidables[index].set(collidables[last]);
            // Swap constraint lists so no list is shared between slots.
            IntList t = constraints[index];
            constraints[index] = constraints[last];
            constraints[last] = t;
            indexToHandle[index] = indexToHandle[last];
            movedHandle[0] = indexToHandle[index];
        }
        constraints[last].clear();
        count = last;
        return moved;
    }

    public void clear() {
        for (int i = 0; i < count; ++i)
            constraints[i].clear();
        count = 0;
    }
}
