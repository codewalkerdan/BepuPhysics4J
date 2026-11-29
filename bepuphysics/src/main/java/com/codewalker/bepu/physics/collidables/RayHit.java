package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.utilities.Vector3;

/** Output of a ray test: parametric distance along the ray direction and surface normal. */
public final class RayHit {
    public float t;
    public final Vector3 normal = new Vector3();
}
