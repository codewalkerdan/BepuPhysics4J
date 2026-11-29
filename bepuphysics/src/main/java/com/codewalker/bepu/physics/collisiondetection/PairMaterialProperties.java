package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.constraints.SpringSettings;

/** Material properties governing a contact constraint. Port of BepuPhysics.CollisionDetection.PairMaterialProperties. */
public final class PairMaterialProperties {
    public float frictionCoefficient;
    public float maximumRecoveryVelocity;
    public final SpringSettings contactSpringSettings = new SpringSettings();

    public PairMaterialProperties() {
    }

    public PairMaterialProperties(float frictionCoefficient, float maximumRecoveryVelocity, SpringSettings springSettings) {
        set(frictionCoefficient, maximumRecoveryVelocity, springSettings);
    }

    public PairMaterialProperties set(float frictionCoefficient, float maximumRecoveryVelocity, SpringSettings springSettings) {
        this.frictionCoefficient = frictionCoefficient;
        this.maximumRecoveryVelocity = maximumRecoveryVelocity;
        this.contactSpringSettings.set(springSettings);
        return this;
    }

    public PairMaterialProperties set(PairMaterialProperties other) {
        return set(other.frictionCoefficient, other.maximumRecoveryVelocity, other.contactSpringSettings);
    }
}
