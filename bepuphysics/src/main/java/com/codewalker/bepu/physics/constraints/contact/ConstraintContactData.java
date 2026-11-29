package com.codewalker.bepu.physics.constraints.contact;

import com.codewalker.bepu.utilities.Vector3;

/** Per contact data for a convex contact constraint description. Port of ConstraintContactData. */
public final class ConstraintContactData {
    public final Vector3 offsetA = new Vector3();
    public float penetrationDepth;
}
