package com.codewalker.bepu.physics.constraints;

/** Description of a constraint that can be added to the solver. Port of BepuPhysics.Constraints.IConstraintDescription. */
public interface IConstraintDescription {
    /** Type id of the constraint; must match the processor registered with the solver. */
    int constraintTypeId();

    /** Creates the processor for this constraint type (used when registering types). */
    TypeProcessor createTypeProcessor();

    /** Writes this description into the type batch slot. */
    void applyDescription(TypeBatch batch, int indexInTypeBatch);

    /** Reads the description stored in the type batch slot into this object. */
    void buildDescription(TypeBatch batch, int indexInTypeBatch);
}
