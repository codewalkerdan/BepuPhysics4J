package com.codewalker.bepu.physics.collidables;

/** Port of BepuPhysics.Collidables.IShape. */
public interface IShape {
    /** Unique type id of this shape type. Must be in [0, 127]. */
    int typeId();

    /** Returns a copy of this shape. The shapes collection stores copies to emulate C# value semantics. */
    IShape copy();
}
