package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.StaticHandle;

/**
 * Packed reference to a body or static collidable: mobility in the top 2 bits, handle in the lower 30.
 * Port of BepuPhysics.Collidables.CollidableReference. Internally the engine passes the packed int; this record is
 * a convenience wrapper for the public API.
 */
public record CollidableReference(int packed) {

    public static int pack(CollidableMobility mobility, int handle) {
        return (mobility.ordinal() << 30) | handle;
    }

    public static CollidableReference ofBody(CollidableMobility mobility, BodyHandle handle) {
        return new CollidableReference(pack(mobility, handle.value()));
    }

    public static CollidableReference ofStatic(StaticHandle handle) {
        return new CollidableReference(pack(CollidableMobility.STATIC, handle.value()));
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
        return new BodyHandle(rawHandleOf(packed));
    }

    public StaticHandle staticHandle() {
        return new StaticHandle(rawHandleOf(packed));
    }

    @Override
    public String toString() {
        return mobility() + "[" + rawHandleValue() + "]";
    }
}
