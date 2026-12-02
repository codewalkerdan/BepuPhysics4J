package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.StaticHandle;

/**
 * Packed reference to a body or static collidable: mobility in the top 2 bits, handle in the lower 30.
 * Port of BepuPhysics.Collidables.CollidableReference. Internally the engine passes the packed int; this record is
 * a convenience wrapper for the public API.
 */
public record CollidableReference(int packed) {
    /**
     * Shared instances per packed value (per mobility, indexed by handle), so hot paths like the narrow phase callbacks
     * don't allocate a record per pair per frame. Records are immutable with final fields, so instances can be shared
     * between threads and simulations; a racing miss just creates an equal duplicate.
     */
    private static final CollidableReference[][] CACHE = new CollidableReference[4][];
    private static final int CACHE_HANDLE_LIMIT = 1 << 24;

    /** Returns a shared reference for the packed value (equal to {@code new CollidableReference(packed)}). */
    public static CollidableReference of(int packed) {
        int mobility = packed >>> 30, handle = packed & 0x3FFFFFFF;
        CollidableReference[] row = CACHE[mobility];
        if (row != null && handle < row.length) {
            CollidableReference cached = row[handle];
            if (cached != null)
                return cached;
        }
        CollidableReference reference = new CollidableReference(packed);
        if (handle < CACHE_HANDLE_LIMIT)
            store(mobility, handle, reference);
        return reference;
    }

    private static synchronized void store(int mobility, int handle, CollidableReference reference) {
        CollidableReference[] row = CACHE[mobility];
        if (row == null || handle >= row.length) {
            int length = Math.max(64, Math.max(handle + 1, row == null ? 0 : row.length * 2));
            row = row == null ? new CollidableReference[length] : java.util.Arrays.copyOf(row, length);
            CACHE[mobility] = row;
        }
        row[handle] = reference;
    }

    public static int pack(CollidableMobility mobility, int handle) {
        return (mobility.ordinal() << 30) | handle;
    }

    public static CollidableReference ofBody(CollidableMobility mobility, BodyHandle handle) {
        return of(pack(mobility, handle.value()));
    }

    public static CollidableReference ofStatic(StaticHandle handle) {
        return of(pack(CollidableMobility.STATIC, handle.value()));
    }

    public static CollidableMobility mobilityOf(int packed) {
        return CollidableMobility.fromOrdinal(packed >>> 30);
    }

    public static int rawHandleOf(int packed) {
        return packed & 0x3FFFFFFF;
    }

    public CollidableMobility mobility() {
        return mobilityOf(packed);
    }

    public int rawHandleValue() {
        return rawHandleOf(packed);
    }

    public BodyHandle bodyHandle() {
        return BodyHandle.of(rawHandleOf(packed));
    }

    public StaticHandle staticHandle() {
        return StaticHandle.of(rawHandleOf(packed));
    }

    @Override
    public String toString() {
        return mobility() + "[" + rawHandleValue() + "]";
    }
}
