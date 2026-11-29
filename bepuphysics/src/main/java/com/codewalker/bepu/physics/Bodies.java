package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IdPool;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.Arrays;

/**
 * Collection of all bodies in the simulation. Port of BepuPhysics.Bodies.
 * <p>
 * Set 0 is the active set; sets &gt; 0 are sleeping islands created by {@link IslandSleeper}. Sleeping bodies keep their
 * handles, and their collidables live in the broad phase static tree.
 */
public final class Bodies {
    /** Maps handle value to set index. -1 if the handle is unused. */
    public int[] handleToSetIndex;
    /** Maps handle value to index within its set. */
    public int[] handleToIndex;
    final IdPool handlePool;
    /** Body sets: index 0 is the active set, higher indices are sleeping islands (null when unused). */
    public BodySet[] sets;
    IslandAwakener awakener;
    IslandSleeper sleeper;
    final Shapes shapes;
    final BroadPhase broadPhase;
    Solver solver;

    private final Vector3 boundsMin = new Vector3();
    private final Vector3 boundsMax = new Vector3();
    private final int[] movedHandle = new int[1];

    public Bodies(Shapes shapes, BroadPhase broadPhase, int initialBodyCapacity) {
        this.shapes = shapes;
        this.broadPhase = broadPhase;
        int capacity = Math.max(1, initialBodyCapacity);
        handleToSetIndex = new int[capacity];
        handleToIndex = new int[capacity];
        Arrays.fill(handleToSetIndex, -1);
        Arrays.fill(handleToIndex, -1);
        handlePool = new IdPool(capacity);
        sets = new BodySet[]{new BodySet(capacity)};
    }

    void initialize(Solver solver) {
        this.solver = solver;
    }

    void ensureSetCapacity(int setCount) {
        if (setCount > sets.length)
            sets = Arrays.copyOf(sets, Math.max(setCount, sets.length * 2));
    }

    /** Returns true if the body is in the active set. */
    public boolean isAwake(BodyHandle handle) {
        validateExistingHandle(handle.value());
        return handleToSetIndex[handle.value()] == 0;
    }

    /** Number of bodies in sleeping sets. */
    public int getSleepingCount() {
        int count = 0;
        for (int i = 1; i < sets.length; ++i)
            if (sets[i] != null)
                count += sets[i].count;
        return count;
    }

    public BodySet getActiveSet() {
        return sets[0];
    }

    /** Matches Bodies.IsKinematic: all inverse mass and inertia components are zero. */
    public static boolean isKinematic(BodyInertia inertia) {
        return inertia.isKinematic();
    }

    public boolean bodyExists(BodyHandle handle) {
        int h = handle.value();
        return h >= 0 && h < handleToSetIndex.length && handleToSetIndex[h] >= 0;
    }

    void validateExistingHandle(int handle) {
        if (handle < 0 || handle >= handleToSetIndex.length || handleToSetIndex[handle] < 0)
            throw new IllegalArgumentException("Body handle " + handle + " does not exist.");
    }

    private void ensureHandleCapacity(int handle) {
        if (handle >= handleToSetIndex.length) {
            int oldLength = handleToSetIndex.length;
            int newLength = Math.max(handle + 1, oldLength * 2);
            handleToSetIndex = Arrays.copyOf(handleToSetIndex, newLength);
            handleToIndex = Arrays.copyOf(handleToIndex, newLength);
            Arrays.fill(handleToSetIndex, oldLength, newLength, -1);
            Arrays.fill(handleToIndex, oldLength, newLength, -1);
        }
    }

    private int mobilityPacked(int handle, BodyInertia localInertia) {
        return CollidableReference.pack(isKinematic(localInertia) ? CollidableMobility.KINEMATIC : CollidableMobility.DYNAMIC, handle);
    }

    private void addCollidableToBroadPhase(int handle, RigidPose pose, BodyInertia localInertia, Collidable collidable) {
        shapes.updateBounds(pose.orientation, collidable.shape, boundsMin, boundsMax);
        boundsMin.add(pose.position);
        boundsMax.add(pose.position);
        collidable.broadPhaseIndex = broadPhase.addActive(mobilityPacked(handle, localInertia), boundsMin, boundsMax);
    }

    private void removeCollidableFromBroadPhase(Collidable collidable) {
        // The broad phase's leaf move listener fixes the index of any moved leaf.
        broadPhase.removeActiveAt(collidable.broadPhaseIndex);
        collidable.broadPhaseIndex = -1;
    }

    /** Updates the broad phase index of a body's collidable after its leaf moved. Called by the leaf move listener. */
    void onLeafMoved(int handle, int newIndex) {
        sets[handleToSetIndex[handle]].collidables[handleToIndex[handle]].broadPhaseIndex = newIndex;
    }

    /** Adds a body to the simulation. */
    public BodyHandle add(BodyDescription description) {
        float orientationLength = description.pose.orientation.length();
        if (Math.abs(orientationLength - 1) > 1e-3f)
            throw new IllegalArgumentException("Orientation should be initialized to a unit length quaternion.");
        int handle = handlePool.take();
        ensureHandleCapacity(handle);
        BodySet active = sets[0];
        int index = active.add(description, handle);
        handleToSetIndex[handle] = 0;
        handleToIndex[handle] = index;
        Collidable collidable = active.collidables[index];
        if (collidable.shape.exists())
            addCollidableToBroadPhase(handle, description.pose, description.localInertia, collidable);
        else
            collidable.broadPhaseIndex = -1;
        if (solver != null)
            solver.onBodyAdded(handle);
        return new BodyHandle(handle);
    }

    /** Removes the active body at the given index, along with all constraints connected to it. */
    public void removeAt(int activeBodyIndex) {
        BodySet active = sets[0];
        IntList constraints = active.constraints[activeBodyIndex];
        for (int i = constraints.count - 2; i >= 0; i -= 2) {
            solver.remove(new ConstraintHandle(constraints.span[i]));
        }
        int handle = active.indexToHandle[activeBodyIndex];
        Collidable collidable = active.collidables[activeBodyIndex];
        if (collidable.shape.exists())
            removeCollidableFromBroadPhase(collidable);
        if (active.removeAt(activeBodyIndex, movedHandle)) {
            int moved = movedHandle[0];
            int movedOriginalIndex = active.count; // the last slot
            handleToIndex[moved] = activeBodyIndex;
            solver.updateForBodyMemoryMove(movedOriginalIndex, activeBodyIndex);
        }
        if (solver != null)
            solver.onBodyRemoved(handle);
        handlePool.returnId(handle);
        handleToSetIndex[handle] = -1;
        handleToIndex[handle] = -1;
    }

    /** Removes a body. If it sleeps, its island is woken first (as in bepu). */
    public void remove(BodyHandle handle) {
        validateExistingHandle(handle.value());
        awakener.awakenBody(handle.value());
        removeAt(handleToIndex[handle.value()]);
    }

    /** Updates the broad phase bounds of a body to match its current pose and shape. */
    public void updateBounds(BodyHandle handle) {
        int h = handle.value();
        BodySet set = sets[handleToSetIndex[h]];
        int index = handleToIndex[h];
        Collidable collidable = set.collidables[index];
        if (collidable.shape.exists()) {
            RigidPose pose = set.poses[index];
            shapes.updateBounds(pose.orientation, collidable.shape, boundsMin, boundsMax);
            boundsMin.add(pose.position);
            boundsMax.add(pose.position);
            // Sleeping bodies live in the static tree.
            if (handleToSetIndex[h] == 0)
                broadPhase.updateActiveBounds(collidable.broadPhaseIndex, boundsMin, boundsMax);
            else
                broadPhase.updateStaticBounds(collidable.broadPhaseIndex, boundsMin, boundsMax);
        }
    }

    /** Changes the shape of a body, updating the broad phase. Use {@link #applyDescription} to change inertia too. */
    public void setShape(BodyHandle handle, TypedIndex newShape) {
        int h = handle.value();
        validateExistingHandle(h);
        awakener.awakenBody(h);
        int index = handleToIndex[h];
        BodySet set = sets[handleToSetIndex[h]];
        Collidable collidable = set.collidables[index];
        TypedIndex oldShape = collidable.shape;
        collidable.shape = newShape;
        if (oldShape.exists() && !newShape.exists()) {
            removeCollidableFromBroadPhase(collidable);
        } else if (!oldShape.exists() && newShape.exists()) {
            addCollidableToBroadPhase(h, set.poses[index], set.localInertias[index], collidable);
        } else if (newShape.exists()) {
            updateBounds(handle);
        }
    }

    /** Applies a description to an existing body. Changing between kinematic and dynamic is supported for unconstrained bodies. */
    public void applyDescription(BodyHandle handle, BodyDescription description) {
        int h = handle.value();
        validateExistingHandle(h);
        awakener.awakenBody(h);
        int index = handleToIndex[h];
        BodySet set = sets[handleToSetIndex[h]];
        boolean previouslyKinematic = isKinematic(set.localInertias[index]);
        boolean nowKinematic = isKinematic(description.localInertia);
        TypedIndex oldShape = set.collidables[index].shape;
        int broadPhaseIndex = set.collidables[index].broadPhaseIndex;
        set.applyDescriptionByIndex(index, description);
        set.collidables[index].broadPhaseIndex = broadPhaseIndex;
        TypedIndex newShape = set.collidables[index].shape;
        set.collidables[index].shape = oldShape;
        setShape(handle, newShape);
        if (previouslyKinematic != nowKinematic) {
            Collidable collidable = set.collidables[index];
            if (collidable.broadPhaseIndex >= 0)
                broadPhase.activeLeaves[collidable.broadPhaseIndex] = mobilityPacked(h, description.localInertia);
            solver.updateForKinematicStateChange(h, index, previouslyKinematic, nowKinematic);
        }
        updateBounds(handle);
    }

    /** Gets a convenience reference to the body. */
    public BodyReference getBodyReference(BodyHandle handle) {
        return new BodyReference(handle, this);
    }

    public int getActiveCount() {
        return sets[0].count;
    }

    public void clear() {
        sets[0].clear();
        for (int i = 1; i < sets.length; ++i)
            sets[i] = null;
        Arrays.fill(handleToSetIndex, -1);
        Arrays.fill(handleToIndex, -1);
        handlePool.clear();
    }
}
