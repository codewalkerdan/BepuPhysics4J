package com.codewalker.bepu.physics.collidables;

/**
 * Pair of collidables in sorted order (see NarrowPhase.sortCollidableReferencesForPair).
 * Port of BepuPhysics.CollisionDetection.CollidablePair; the packed long is used as the pair cache key.
 */
public record CollidablePair(CollidableReference a, CollidableReference b) {
    public static long pack(int packedA, int packedB) {
        return ((long) packedA << 32) | (packedB & 0xFFFFFFFFL);
    }

    public static int unpackA(long key) {
        return (int) (key >>> 32);
    }

    public static int unpackB(long key) {
        return (int) key;
    }

    public long packed() {
        return pack(a.packed(), b.packed());
    }

    public static CollidablePair fromPacked(long key) {
        return new CollidablePair(new CollidableReference(unpackA(key)), new CollidableReference(unpackB(key)));
    }
}
