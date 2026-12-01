package com.codewalker.bepu.demos;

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
 * Narrow phase callbacks that prune collisions between members of a group of objects, using a
 * {@link SubgroupCollisionFilter} per body. Port of the bepu demos' {@code SubgroupFilteredCallbacks}.
 * <p>
 * Differences from bepu: a body without a filter collides with everything (bepu requires every body to have one), and
 * pairs without a dynamic body are skipped, as in {@link DemoCallbacks.NarrowPhase}.
 */
public final class SubgroupFilteredCallbacks implements INarrowPhaseCallbacks {
    public final CollidableProperty<SubgroupCollisionFilter> collisionFilters;
    public float frictionCoefficient = 1;
    public float maximumRecoveryVelocity = 2;
    public final SpringSettings contactSpringiness = new SpringSettings(30, 1);

    public SubgroupFilteredCallbacks(CollidableProperty<SubgroupCollisionFilter> collisionFilters) {
        this.collisionFilters = collisionFilters;
    }

    @Override
    public void initialize(Simulation simulation) {
        collisionFilters.initialize(simulation);
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
        // Two statics never pair, and pairs are ordered so a static is always b.
        if (b.mobility() != CollidableMobility.STATIC) {
            SubgroupCollisionFilter filterA = collisionFilters.get(a.bodyHandle());
            SubgroupCollisionFilter filterB = collisionFilters.get(b.bodyHandle());
            if (filterA != null && filterB != null && !SubgroupCollisionFilter.allowCollision(filterA, filterB))
                return false;
        }
        return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
    }

    @Override
    public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
        pairMaterial.set(frictionCoefficient, maximumRecoveryVelocity, contactSpringiness);
        return true;
    }
}
