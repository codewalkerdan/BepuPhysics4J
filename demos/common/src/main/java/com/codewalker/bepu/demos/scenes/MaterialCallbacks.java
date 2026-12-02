package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;

/**
 * Narrow phase callbacks with a material per body and static: friction multiplies, and the material with the larger
 * recovery velocity supplies the contact spring. Port of the FrictionCallbacks/BounceCallbacks of bepu's FrictionDemo
 * and BouncinessDemo.
 */
final class MaterialCallbacks implements INarrowPhaseCallbacks {
    record SimpleMaterial(SpringSettings springSettings, float frictionCoefficient, float maximumRecoveryVelocity) {
    }

    final CollidableProperty<SimpleMaterial> collidableMaterials = new CollidableProperty<>();

    @Override
    public void initialize(Simulation simulation) {
        collidableMaterials.initialize(simulation);
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
        return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
    }

    @Override
    public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
        SimpleMaterial a = collidableMaterials.get(pair.a()), b = collidableMaterials.get(pair.b());
        float maximumRecoveryVelocity = Math.max(a.maximumRecoveryVelocity(), b.maximumRecoveryVelocity());
        pairMaterial.set(a.frictionCoefficient() * b.frictionCoefficient(), maximumRecoveryVelocity,
                maximumRecoveryVelocity == a.maximumRecoveryVelocity() ? a.springSettings() : b.springSettings());
        return true;
    }
}
