package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.utilities.FloatRef;

/** Narrow phase callbacks that never generate contacts (for query demos). Port of RayCastingDemo.NoCollisionCallbacks. */
final class NoCollisionCallbacks implements INarrowPhaseCallbacks {
    @Override
    public void initialize(Simulation simulation) {
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
        return false;
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) {
        return false;
    }

    @Override
    public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
        return false;
    }
}
