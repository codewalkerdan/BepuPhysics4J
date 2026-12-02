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
 * Stops bodies close to each other in the same rope from colliding. Port of the RopeNarrowPhaseCallbacks shared by
 * bepu's rope demos.
 */
final class RopeNarrowPhaseCallbacks implements INarrowPhaseCallbacks {
    /** Which rope a body belongs to and where in it. Collidables without a filter count as rope 0, index 0. */
    record RopeFilter(short ropeIndex, short indexInRope) {
        static final RopeFilter NONE = new RopeFilter((short) 0, (short) 0);
    }

    final CollidableProperty<RopeFilter> filters;
    final PairMaterialProperties material;
    final int minimumDistanceForCollisions;

    RopeNarrowPhaseCallbacks(CollidableProperty<RopeFilter> filters, PairMaterialProperties material, int minimumDistanceForCollisions) {
        this.filters = filters;
        this.material = material;
        this.minimumDistanceForCollisions = minimumDistanceForCollisions;
    }

    RopeNarrowPhaseCallbacks(CollidableProperty<RopeFilter> filters, PairMaterialProperties material) {
        this(filters, material, 3);
    }

    RopeNarrowPhaseCallbacks(CollidableProperty<RopeFilter> filters) {
        this(filters, new PairMaterialProperties(1, 2, new SpringSettings(30, 1)), 3);
    }

    @Override
    public void initialize(Simulation simulation) {
        filters.initialize(simulation);
    }

    private RopeFilter filter(CollidableReference reference) {
        RopeFilter filter = filters.get(reference);
        return filter == null ? RopeFilter.NONE : filter;
    }

    @Override
    public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
        RopeFilter aFilter = filter(a), bFilter = filter(b);
        return (aFilter.ropeIndex() != bFilter.ropeIndex() || Math.abs(aFilter.indexInRope() - bFilter.indexInRope()) > minimumDistanceForCollisions)
                && (a.mobility() == CollidableMobility.DYNAMIC || b.mobility() == CollidableMobility.DYNAMIC);
    }

    @Override
    public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
        pairMaterial.set(material);
        return true;
    }
}
