package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;

import java.util.Arrays;

/**
 * Convenience collection that stores extra properties about bodies and statics, indexed by the body or static handle.
 * Port of bepu's {@code CollidableProperty<T>}, typically used by narrow phase callbacks (for example collision
 * filters). Bodies and statics have separate handle spaces, so each gets its own array.
 * <p>
 * Bepu hands out {@code ref T} into an unmanaged buffer; Java stores references instead. Use {@link #set} (the
 * counterpart of bepu's {@code Allocate}, which also grows the storage) to attach a value, then {@link #get} to read it,
 * mutating the returned object in place if {@code T} is mutable. Slots never written read as {@code null}. As in bepu,
 * removing a body or static does not clear its slot; a later object reusing the handle sees the old value until it is
 * set again.
 *
 * @param <T> type of the stored data
 */
public final class CollidableProperty<T> {
    private Simulation simulation;
    private Object[] bodyData;
    private Object[] staticData;

    /**
     * Constructs a collection whose simulation is supplied later through {@link #initialize(Simulation)}. This is the
     * usual form for narrow phase callbacks, which exist before the simulation does.
     */
    public CollidableProperty() {
    }

    /** Constructs a collection tracking the bodies and statics of {@code simulation}. */
    public CollidableProperty(Simulation simulation) {
        initialize(simulation);
    }

    /**
     * Initializes the collection if it was constructed without a simulation.
     *
     * @throws IllegalStateException if a simulation was already supplied
     */
    public void initialize(Simulation simulation) {
        if (this.simulation != null)
            throw new IllegalStateException("initialize should only be used on a collection which was constructed without a simulation.");
        this.simulation = simulation;
        bodyData = new Object[capacityForCount(simulation.bodies.handleToSetIndex.length)];
        staticData = new Object[capacityForCount(simulation.statics.handleToIndex.length)];
    }

    /** Returns the simulation whose handles this collection is indexed by, or null before initialization. */
    public Simulation simulation() {
        return simulation;
    }

    /** Gets the value associated with a body handle, or null if none was set. */
    @SuppressWarnings("unchecked")
    public T get(BodyHandle bodyHandle) {
        assert simulation.bodies.bodyExists(bodyHandle);
        int h = bodyHandle.value();
        return h < bodyData.length ? (T) bodyData[h] : null;
    }

    /** Gets the value associated with a static handle, or null if none was set. */
    @SuppressWarnings("unchecked")
    public T get(StaticHandle staticHandle) {
        assert simulation.statics.staticExists(staticHandle);
        int h = staticHandle.value();
        return h < staticData.length ? (T) staticData[h] : null;
    }

    /** Gets the value associated with a collidable, or null if none was set. */
    public T get(CollidableReference collidable) {
        return collidable.mobility() == CollidableMobility.STATIC ? get(collidable.staticHandle()) : get(collidable.bodyHandle());
    }

    /** Ensures there is space for the body handle and stores {@code value} for it. Returns {@code value}. */
    public T set(BodyHandle bodyHandle, T value) {
        assert simulation.bodies.bodyExists(bodyHandle) : "The body should exist before any property is created for it.";
        int h = bodyHandle.value();
        if (h >= bodyData.length)
            bodyData = Arrays.copyOf(bodyData, capacityForCount(simulation.bodies.handlePool.getHighestPossiblyClaimedId() + 1));
        bodyData[h] = value;
        return value;
    }

    /** Ensures there is space for the static handle and stores {@code value} for it. Returns {@code value}. */
    public T set(StaticHandle staticHandle, T value) {
        assert simulation.statics.staticExists(staticHandle) : "The static should exist before any property is created for it.";
        int h = staticHandle.value();
        if (h >= staticData.length)
            staticData = Arrays.copyOf(staticData, capacityForCount(simulation.statics.handlePool.getHighestPossiblyClaimedId() + 1));
        staticData[h] = value;
        return value;
    }

    /** Ensures there is space for the collidable and stores {@code value} for it. Returns {@code value}. */
    public T set(CollidableReference collidable, T value) {
        return collidable.mobility() == CollidableMobility.STATIC ? set(collidable.staticHandle(), value) : set(collidable.bodyHandle(), value);
    }

    /** Ensures that the body storage can hold at least {@code capacity} handles. */
    public void ensureBodyCapacity(int capacity) {
        int target = capacityForCount(Math.max(simulation.bodies.handlePool.getHighestPossiblyClaimedId() + 1, capacity));
        if (target > bodyData.length)
            bodyData = Arrays.copyOf(bodyData, target);
    }

    /** Ensures that the static storage can hold at least {@code capacity} handles. */
    public void ensureStaticCapacity(int capacity) {
        int target = capacityForCount(Math.max(simulation.statics.handlePool.getHighestPossiblyClaimedId() + 1, capacity));
        if (target > staticData.length)
            staticData = Arrays.copyOf(staticData, target);
    }

    /** Shrinks the body storage to the smallest capacity that still covers every claimed body handle. */
    public void compactBodies() {
        int target = capacityForCount(simulation.bodies.handlePool.getHighestPossiblyClaimedId() + 1);
        if (target < bodyData.length)
            bodyData = Arrays.copyOf(bodyData, target);
    }

    /** Shrinks the static storage to the smallest capacity that still covers every claimed static handle. */
    public void compactStatics() {
        int target = capacityForCount(simulation.statics.handlePool.getHighestPossiblyClaimedId() + 1);
        if (target < staticData.length)
            staticData = Arrays.copyOf(staticData, target);
    }

    /** Releases the stored values. The collection must be initialized again before reuse. */
    public void dispose() {
        bodyData = null;
        staticData = null;
        simulation = null;
    }

    /** Next power of two at or above {@code count} (minimum 1), like bepu's BufferPool.GetCapacityForCount. */
    private static int capacityForCount(int count) {
        return count <= 1 ? 1 : Integer.highestOneBit(count - 1) << 1;
    }
}
