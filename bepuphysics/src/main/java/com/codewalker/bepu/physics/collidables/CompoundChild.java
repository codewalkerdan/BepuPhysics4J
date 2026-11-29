package com.codewalker.bepu.physics.collidables;

import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** A convex child of a compound: its shape and pose relative to the compound's center. Port of BepuPhysics.Collidables.CompoundChild. */
public final class CompoundChild {
    public final Quaternion localOrientation = Quaternion.identity();
    public final Vector3 localPosition = new Vector3();
    /** Index of the child's (convex) shape in the simulation's {@link Shapes}. */
    public TypedIndex shapeIndex;

    public CompoundChild(RigidPose localPose, TypedIndex shapeIndex) {
        this(localPose.position, localPose.orientation, shapeIndex);
    }

    public CompoundChild(Vector3 localPosition, Quaternion localOrientation, TypedIndex shapeIndex) {
        this.localPosition.set(localPosition);
        this.localOrientation.set(localOrientation);
        this.shapeIndex = shapeIndex;
    }

    public CompoundChild copy() {
        return new CompoundChild(localPosition, localOrientation, shapeIndex);
    }

    /**
     * Port of Compound.GetRotatedChildPose: the child's pose relative to the compound's position (not rotated back into
     * the compound's local space) when the compound has the given orientation.
     */
    public static void getRotatedChildPose(Vector3 localPosition, Quaternion localOrientation, Quaternion parentOrientation,
                                           Vector3 rotatedPosition, Quaternion rotatedOrientation) {
        Quaternion.concatenate(localOrientation, parentOrientation, rotatedOrientation);
        Quaternion.transform(localPosition, parentOrientation, rotatedPosition);
    }

    @Override
    public String toString() {
        return "CompoundChild(" + shapeIndex + " at " + localPosition + ", " + localOrientation + ")";
    }
}
