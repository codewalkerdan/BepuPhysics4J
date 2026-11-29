package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IdPool;

import java.util.Arrays;

/**
 * Collection of all shapes in a simulation, grouped by type. Port of BepuPhysics.Collidables.Shapes.
 * Shapes are stored as copies (C# value semantics); use {@link #getShape(TypedIndex)} to modify a stored shape in place.
 */
public final class Shapes {
    /** One batch per shape type id. */
    public static final class ShapeBatch {
        public final int typeId;
        IShape[] shapes;
        final IdPool idPool;

        ShapeBatch(int typeId, int initialCapacity) {
            this.typeId = typeId;
            shapes = new IShape[Math.max(1, initialCapacity)];
            idPool = new IdPool(initialCapacity);
        }

        int add(IShape shape) {
            int index = idPool.take();
            if (index >= shapes.length)
                shapes = Arrays.copyOf(shapes, Math.max(index + 1, shapes.length * 2));
            shapes[index] = shape;
            return index;
        }

        void remove(int index) {
            shapes[index] = null;
            idPool.returnId(index);
        }

        public IShape get(int index) {
            return shapes[index];
        }

        /** Exclusive upper bound on the indices of shapes in this batch. */
        public int capacity() {
            return idPool.getHighestPossiblyClaimedId() + 1;
        }
    }

    private ShapeBatch[] batches = new ShapeBatch[16];
    private int registeredTypeSpan;
    private final int initialCapacityPerTypeBatch;

    public Shapes() {
        this(128);
    }

    public Shapes(int initialCapacityPerTypeBatch) {
        this.initialCapacityPerTypeBatch = initialCapacityPerTypeBatch;
    }

    /** Number of type slots (highest registered type id + 1). */
    public int getRegisteredTypeSpan() {
        return registeredTypeSpan;
    }

    public ShapeBatch getBatch(int typeId) {
        return typeId < batches.length ? batches[typeId] : null;
    }

    /** Adds a copy of the shape and returns its typed index. */
    public TypedIndex add(IShape shape) {
        int typeId = shape.typeId();
        if (typeId < 0 || typeId > 127)
            throw new IllegalArgumentException("Shape type ids must be in [0, 127].");
        if (typeId >= batches.length)
            batches = Arrays.copyOf(batches, Math.max(typeId + 1, batches.length * 2));
        if (batches[typeId] == null) {
            batches[typeId] = new ShapeBatch(typeId, initialCapacityPerTypeBatch);
            registeredTypeSpan = Math.max(registeredTypeSpan, typeId + 1);
        }
        int index = batches[typeId].add(shape.copy());
        return TypedIndex.of(typeId, index);
    }

    /** Returns the stored shape (mutable; changes affect all collidables using it). */
    @SuppressWarnings("unchecked")
    public <T extends IShape> T getShape(TypedIndex index) {
        return (T) batches[index.type()].shapes[index.index()];
    }

    public IShape getShape(int typeId, int index) {
        return batches[typeId].shapes[index];
    }

    /** Removes a shape. Does not remove child shapes of compounds. */
    public void remove(TypedIndex shapeIndex) {
        if (shapeIndex.exists())
            batches[shapeIndex.type()].remove(shapeIndex.index());
    }

    /**
     * Removes the shape and, for compound shapes, the child shapes they reference. Port of
     * Shapes.RecursivelyRemoveAndDispose. Child shapes shared with other compounds are removed too, as in bepu.
     */
    public void recursivelyRemoveAndDispose(TypedIndex shapeIndex) {
        if (!shapeIndex.exists())
            return;
        IShape shape = getShape(shapeIndex.type(), shapeIndex.index());
        if (shape instanceof ICompoundShape compound) {
            for (int i = 0; i < compound.childCount(); ++i)
                recursivelyRemoveAndDispose(compound.getChild(i).shapeIndex);
        }
        remove(shapeIndex);
    }

    /** Computes the bounds of a shape (relative to its center) under the given orientation. */
    public void updateBounds(Quaternion orientation, TypedIndex shapeIndex, Vector3 min, Vector3 max) {
        IShape shape = getShape(shapeIndex.type(), shapeIndex.index());
        if (shape instanceof IConvexShape convex) {
            convex.computeBounds(orientation, min, max);
        } else if (shape instanceof IBoundsQueryableCompound compound) {
            compound.computeBounds(orientation, this, min, max);
        } else {
            throw new UnsupportedOperationException("Bounds for shape type " + shape.getClass().getSimpleName() + " are not supported.");
        }
    }

    public void clear() {
        for (ShapeBatch batch : batches) {
            if (batch != null) {
                Arrays.fill(batch.shapes, null);
                batch.idPool.clear();
            }
        }
    }
}
