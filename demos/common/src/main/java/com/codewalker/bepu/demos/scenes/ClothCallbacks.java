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
 * Stops cloth nodes near each other in the same cloth from colliding, so neighbors don't fight the cloth constraints.
 * Port of ClothCallbacks and ClothCollisionFilter from bepu's ClothDemo (also used by the dancer demos).
 */
final class ClothCallbacks implements INarrowPhaseCallbacks {
    /** A node's grid coordinates in its cloth, and which cloth (instance) it belongs to. */
    record ClothCollisionFilter(int x, int y, int instanceId) {
        /** True if the nodes belong to different cloths or are more than minimumDistance apart on either grid axis. */
        static boolean test(ClothCollisionFilter a, ClothCollisionFilter b, int minimumDistance) {
            if (a.instanceId != b.instanceId)
                return true;
            int differenceX = a.x - b.x;
            if (differenceX < -minimumDistance || differenceX > minimumDistance)
                return true;
            int differenceY = a.y - b.y;
            return differenceY < -minimumDistance || differenceY > minimumDistance;
        }
    }

    final CollidableProperty<ClothCollisionFilter> filters;
    final PairMaterialProperties material;
    /** Minimum distance in cloth nodes (on either grid axis) for two nodes of the same cloth to collide. */
    final int minimumDistanceForSelfCollisions;

    ClothCallbacks(CollidableProperty<ClothCollisionFilter> filters, PairMaterialProperties material, int minimumDistanceForSelfCollisions) {
        this.filters = filters;
        this.material = material;
        this.minimumDistanceForSelfCollisions = minimumDistanceForSelfCollisions;
    }

    ClothCallbacks(CollidableProperty<ClothCollisionFilter> filters) {
        this(filters, new PairMaterialProperties(0.25f, 2, new SpringSettings(30, 1)), 3);
    }

    @Override
    public void initialize(Simulation simulation) {
        filters.initialize(simulation);
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
        if (a.mobility() != CollidableMobility.STATIC && b.mobility() != CollidableMobility.STATIC) {
            ClothCollisionFilter filterA = filters.get(a.bodyHandle()), filterB = filters.get(b.bodyHandle());
            if (filterA != null && filterB != null)
                return ClothCollisionFilter.test(filterA, filterB, minimumDistanceForSelfCollisions);
        }
        return a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC;
    }

    @Override
    public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
        pairMaterial.set(material);
        return true;
    }
}
