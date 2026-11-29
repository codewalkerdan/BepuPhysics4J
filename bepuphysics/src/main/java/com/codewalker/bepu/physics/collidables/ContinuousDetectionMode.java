package com.codewalker.bepu.physics.collidables;

/** Port of BepuPhysics.Collidables.ContinuousDetectionMode. */
public enum ContinuousDetectionMode {
    /** Bounding boxes and speculative margins are limited to the speculative margin. */
    DISCRETE,
    /** Bounding boxes expand with velocity, so missed contacts are less likely, but no sweeps are performed. */
    PASSIVE,
    /** Sweep tests find the time of impact for fast moving pairs. (Sweeps are not yet ported; behaves like PASSIVE.) */
    CONTINUOUS
}
