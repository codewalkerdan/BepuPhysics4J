package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

/** Decides whether a pair of children should be swept. Port of bepu's {@code ISweepFilter}. */
@FunctionalInterface
public interface SweepFilter {
    SweepFilter ALLOW_ALL = (childA, childB) -> true;

    /** Child indices are zero for convex (non compound) shapes. */
    boolean allowTest(int childA, int childB);
}
