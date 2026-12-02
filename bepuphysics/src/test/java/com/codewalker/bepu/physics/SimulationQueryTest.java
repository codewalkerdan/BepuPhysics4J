package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/** Simulation.sweep and BroadPhase box queries (SimulationSweepReferenceTest compares sweeps against bepu). */
class SimulationQueryTest {

    private static final class ClosestHit implements ISweepHitHandler {
        CollidableReference collidable;
        float t = Float.NaN;
        final Vector3 location = new Vector3(), normal = new Vector3();
        boolean atZero;
        final Set<CollidableReference> skip = new HashSet<>();

        @Override
        public boolean allowTest(CollidableReference collidable) {
            return !skip.contains(collidable);
        }

        @Override
        public void onHit(FloatRef maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable) {
            if (t < maximumT.value) {
                maximumT.value = t;
                this.t = t;
                this.collidable = collidable;
                location.set(hitLocation);
                normal.set(hitNormal);
            }
        }

        @Override
        public void onHitAtZeroT(FloatRef maximumT, CollidableReference collidable) {
            maximumT.value = 0;
            atZero = true;
            this.collidable = collidable;
        }
    }

    @Test
    void sweepFindsTheClosestCollidable() {
        Simulation simulation = TestCallbacks.create(8, 1);
        StaticHandle ground = simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(100, 1, 100))));
        BodyHandle crate = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(0, 2, 0)),
                new CollidableDescription(simulation.shapes.add(new Box(1, 1, 1)), 0.1f), new BodyActivityDescription(-1)));
        Sphere probe = new Sphere(0.5f);
        BodyVelocity down = new BodyVelocity(new Vector3(0, -10, 0));

        // Falling from y = 10: the crate's top (y = 2.5) is hit first, at t = (10 - 0.5 - 2.5) / 10.
        ClosestHit hit = new ClosestHit();
        simulation.sweep(probe, new RigidPose(new Vector3(0, 10, 0)), down, 2, hit);
        assertEquals(CollidableReference.ofBody(CollidableMobility.KINEMATIC, crate), hit.collidable);
        assertEquals(0.7f, hit.t, 1e-4f);
        assertEquals(1, hit.normal.y, 1e-4f);
        assertEquals(2.5f, hit.location.y, 1e-3f);

        // Filtering out the crate leaves the ground, at t = (10 - 0.5) / 10.
        hit = new ClosestHit();
        hit.skip.add(CollidableReference.ofBody(CollidableMobility.KINEMATIC, crate));
        simulation.sweep(probe, new RigidPose(new Vector3(0, 10, 0)), down, 2, hit);
        assertEquals(CollidableReference.ofStatic(ground), hit.collidable);
        assertEquals(0.95f, hit.t, 1e-4f);

        // Out of range: maximumT too short.
        hit = new ClosestHit();
        simulation.sweep(probe, new RigidPose(new Vector3(0, 10, 0)), down, 0.5f, hit);
        assertNull(hit.collidable);

        // Starting inside the crate: reported at t = 0 without a location.
        hit = new ClosestHit();
        simulation.sweep(probe, new RigidPose(new Vector3(0, 2, 0)), down, 1, hit);
        assertTrue(hit.atZero);
    }

    @Test
    void broadPhaseOverlapsReportCollidablesInTheBox() {
        Simulation simulation = TestCallbacks.create(8, 1);
        var sphere = simulation.shapes.add(new Sphere(0.5f));
        StaticHandle near = simulation.statics.add(new StaticDescription(new Vector3(1, 0, 0), sphere));
        simulation.statics.add(new StaticDescription(new Vector3(10, 0, 0), sphere));
        BodyHandle body = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(new Vector3(-1, 0, 0), Quaternion.identity()),
                new CollidableDescription(sphere, 0.1f), new BodyActivityDescription(-1)));
        List<CollidableReference> found = new ArrayList<>();
        simulation.broadPhase.getOverlaps(new Vector3(-2, -1, -1), new Vector3(2, 1, 1), found::add);
        assertEquals(List.of(CollidableReference.ofBody(CollidableMobility.KINEMATIC, body), CollidableReference.ofStatic(near)), found);
    }
}
