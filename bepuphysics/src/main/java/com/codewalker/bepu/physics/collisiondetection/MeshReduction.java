package com.codewalker.bepu.physics.collisiondetection;

/**
 * Constants of BepuPhysics.CollisionDetection.MeshReduction used by the triangle testers. The mesh boundary smoothing
 * itself is not ported yet.
 */
public final class MeshReduction {
    /** Added to a triangle contact's feature id when the contact normal is the triangle's face normal. */
    public static final int FACE_COLLISION_FLAG = 32768;
    /** Minimum dot product between the contact normal and the face normal for a contact to count as a face collision. */
    public static final float MINIMUM_DOT_FOR_FACE_COLLISION = 0.999999f;

    private MeshReduction() {
    }
}
