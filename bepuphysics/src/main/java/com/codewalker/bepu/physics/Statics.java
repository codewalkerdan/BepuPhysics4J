package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IdPool;

import java.util.Arrays;

/** Collection of static collidables. Port of BepuPhysics.Statics. */
public final class Statics {
    public int[] handleToIndex;
    public int[] indexToHandle;
    public RigidPose[] poses;
    public TypedIndex[] shapes;
    public ContinuousDetection[] continuity;
    public int[] broadPhaseIndices;
    public int count;
    final IdPool handlePool;
    final Shapes shapeSet;
    final BroadPhase broadPhase;
    IslandAwakener awakener;
    private final Vector3 boundsMin = new Vector3();
    private final Vector3 boundsMax = new Vector3();

    public Statics(Shapes shapes, BroadPhase broadPhase, int initialCapacity) {
        this.shapeSet = shapes;
        this.broadPhase = broadPhase;
        int capacity = Math.max(1, initialCapacity);
        handleToIndex = new int[capacity];
        Arrays.fill(handleToIndex, -1);
        indexToHandle = new int[capacity];
        this.shapes = new TypedIndex[capacity];
        continuity = new ContinuousDetection[capacity];
        broadPhaseIndices = new int[capacity];
        poses = new RigidPose[capacity];
        for (int i = 0; i < capacity; ++i)
            poses[i] = new RigidPose();
        handlePool = new IdPool(capacity);
    }

    private void ensureCapacity(int capacity) {
        if (capacity > poses.length) {
            int old = poses.length;
            int n = Math.max(capacity, old * 2);
            indexToHandle = Arrays.copyOf(indexToHandle, n);
            poses = Arrays.copyOf(poses, n);
            for (int i = old; i < n; ++i)
                poses[i] = new RigidPose();
            shapes = Arrays.copyOf(shapes, n);
            continuity = Arrays.copyOf(continuity, n);
            broadPhaseIndices = Arrays.copyOf(broadPhaseIndices, n);
        }
    }

    public boolean staticExists(StaticHandle handle) {
        int h = handle.value();
        return h >= 0 && h < handleToIndex.length && handleToIndex[h] >= 0;
    }

    private void computeBounds(int index) {
        RigidPose pose = poses[index];
        shapeSet.updateBounds(pose.orientation, shapes[index], boundsMin, boundsMax);
        boundsMin.add(pose.position);
        boundsMax.add(pose.position);
    }

    public StaticHandle add(StaticDescription description) {
        if (!description.shape.exists())
            throw new IllegalArgumentException("Statics must have a shape.");
        int handle = handlePool.take();
        if (handle >= handleToIndex.length) {
            int old = handleToIndex.length;
            handleToIndex = Arrays.copyOf(handleToIndex, Math.max(handle + 1, old * 2));
            Arrays.fill(handleToIndex, old, handleToIndex.length, -1);
        }
        ensureCapacity(count + 1);
        int index = count++;
        handleToIndex[handle] = index;
        indexToHandle[index] = handle;
        poses[index].set(description.pose);
        shapes[index] = description.shape;
        continuity[index] = description.continuity;
        computeBounds(index);
        // A new static may intersect sleeping bodies; they would never notice, so wake them (as bepu does).
        if (awakener != null)
            awakener.awakenBodiesInBounds(boundsMin, boundsMax);
        broadPhaseIndices[index] = broadPhase.addStatic(CollidableReference.pack(com.codewalker.bepu.physics.collidables.CollidableMobility.STATIC, handle), boundsMin, boundsMax);
        return new StaticHandle(handle);
    }

    public void remove(StaticHandle handle) {
        int h = handle.value();
        if (!staticExists(handle))
            throw new IllegalArgumentException("Static handle " + h + " does not exist.");
        int index = handleToIndex[h];
        int removedBroadPhaseIndex = broadPhaseIndices[index];
        // Sleeping bodies resting on the static must wake to fall.
        if (awakener != null) {
            broadPhase.getStaticBounds(removedBroadPhaseIndex, boundsMin, boundsMax);
            awakener.awakenBodiesInBounds(boundsMin, boundsMax);
        }
        // The broad phase's leaf move listener fixes the index of whichever leaf moved (static or sleeping body).
        broadPhase.removeStaticAt(removedBroadPhaseIndex);
        int last = count - 1;
        if (index < last) {
            int movedHandle = indexToHandle[last];
            poses[index].set(poses[last]);
            shapes[index] = shapes[last];
            continuity[index] = continuity[last];
            broadPhaseIndices[index] = broadPhaseIndices[last];
            indexToHandle[index] = movedHandle;
            handleToIndex[movedHandle] = index;
        }
        count = last;
        handleToIndex[h] = -1;
        handlePool.returnId(h);
    }

    /** Updates the broad phase index of a static after its leaf moved. Called by the leaf move listener. */
    void onLeafMoved(int handle, int newIndex) {
        broadPhaseIndices[handleToIndex[handle]] = newIndex;
    }

    public int getIndex(StaticHandle handle) {
        return handleToIndex[handle.value()];
    }

    public RigidPose getPose(StaticHandle handle) {
        return poses[handleToIndex[handle.value()]];
    }

    public TypedIndex getShape(StaticHandle handle) {
        return shapes[handleToIndex[handle.value()]];
    }

    /** Updates the broad phase bounds after the pose or shape of a static changed. */
    public void updateBounds(StaticHandle handle) {
        int index = handleToIndex[handle.value()];
        // Wake sleeping bodies touching the old and new bounds.
        if (awakener != null) {
            broadPhase.getStaticBounds(broadPhaseIndices[index], boundsMin, boundsMax);
            awakener.awakenBodiesInBounds(boundsMin, boundsMax);
        }
        computeBounds(index);
        if (awakener != null)
            awakener.awakenBodiesInBounds(boundsMin, boundsMax);
        broadPhase.updateStaticBounds(broadPhaseIndices[index], boundsMin, boundsMax);
    }

    public void applyDescription(StaticHandle handle, StaticDescription description) {
        int index = handleToIndex[handle.value()];
        poses[index].set(description.pose);
        shapes[index] = description.shape;
        continuity[index] = description.continuity;
        updateBounds(handle);
    }

    public void clear() {
        Arrays.fill(handleToIndex, -1);
        count = 0;
        handlePool.clear();
    }
}
