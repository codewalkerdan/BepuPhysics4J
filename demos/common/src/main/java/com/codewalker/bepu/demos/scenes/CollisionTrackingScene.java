package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.DefaultTimestepper;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.ConvexContactManifold;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;

import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Collision events aren't the only way to use contacts: the narrow phase callbacks hand contacts to a collision
 * tracker, which keeps each tracked collidable's current and previous contacts for the scene to compare after the
 * timestep (here, spawning a particle for each newly touching contact), with none of the control flow of events. Port
 * of bepu's CollisionTrackingDemo.
 */
public final class CollisionTrackingScene extends DemoScene {
    /** A collidable, or a child of one (child index -1 for the whole collidable). */
    record ContactSource(CollidableReference collidable, int childIndex) {
        static ContactSource of(CollidableReference collidable) {
            return new ContactSource(collidable, -1);
        }
    }

    /** A copy of a pair's contacts; offsets are relative to the pair's collidable A and normals point from B to A. */
    record PairCollision(boolean otherIsAInPair, int count, Vector3[] offsets, Vector3[] normals, float[] depths, int[] featureIds) {
        static PairCollision copy(boolean otherIsA, IContactManifold manifold) {
            int count = manifold.count();
            Vector3[] offsets = new Vector3[count], normals = new Vector3[count];
            float[] depths = new float[count];
            int[] featureIds = new int[count];
            for (int i = 0; i < count; ++i) {
                offsets[i] = manifold.getOffset(i).copy();
                normals[i] = manifold.getNormal(i).copy();
                depths[i] = manifold.getDepth(i);
                featureIds[i] = manifold.getFeatureId(i);
            }
            return new PairCollision(otherIsA, count, offsets, normals, depths, featureIds);
        }

        boolean containsTouchingFeatureId(int featureId) {
            for (int i = 0; i < count; ++i)
                if (featureIds[i] == featureId && depths[i] >= 0)
                    return true;
            return false;
        }
    }

    /** Tracks the collisions of a set of collidables (or their children). */
    static final class CollisionTracker {
        /** Pairs of a tracked collidable in the latest collision detection, and in the one before, keyed by the other collidable. */
        static final class TrackedPairs {
            Map<ContactSource, PairCollision> pairs = new HashMap<>(), previousPairs = new HashMap<>();
        }

        private record Report(ContactSource self, ContactSource other, PairCollision collision) {
        }

        final Map<ContactSource, TrackedPairs> tracked = new HashMap<>();
        private final ConcurrentLinkedQueue<Report> reports = new ConcurrentLinkedQueue<>();
        private Simulation simulation;

        void initialize(Simulation simulation) {
            this.simulation = simulation;
            DefaultTimestepper timestepper = (DefaultTimestepper) simulation.timestepper;
            timestepper.beforeCollisionDetection = this::prepareForNextTimestep;
            timestepper.collisionsDetected = this::flush;
        }

        void track(ContactSource target) {
            if (tracked.putIfAbsent(target, new TrackedPairs()) != null)
                throw new IllegalArgumentException("Object already tracked.");
        }

        void untrack(ContactSource target) {
            if (tracked.remove(target) == null)
                throw new IllegalArgumentException("Object is not tracked.");
        }

        private boolean isAwake(CollidableReference collidable) {
            return collidable.mobility() != CollidableMobility.STATIC && simulation.bodies.handleToSetIndex[collidable.rawHandleValue()] == 0;
        }

        /**
         * Awake tracked collidables start over with an empty set of pairs (the old one becomes the previous). Sleeping ones
         * keep their pairs with sleeping or static collidables, which the narrow phase won't report again.
         */
        private void prepareForNextTimestep() {
            for (Map.Entry<ContactSource, TrackedPairs> entry : tracked.entrySet()) {
                TrackedPairs trackedPairs = entry.getValue();
                if (isAwake(entry.getKey().collidable())) {
                    Map<ContactSource, PairCollision> swap = trackedPairs.previousPairs;
                    trackedPairs.previousPairs = trackedPairs.pairs;
                    trackedPairs.pairs = swap;
                    trackedPairs.pairs.clear();
                } else {
                    var iterator = trackedPairs.pairs.entrySet().iterator();
                    while (iterator.hasNext()) {
                        var pair = iterator.next();
                        if (isAwake(pair.getKey().collidable())) {
                            trackedPairs.previousPairs.put(pair.getKey(), pair.getValue());
                            iterator.remove();
                        }
                    }
                }
            }
        }

        private void flush() {
            Report report;
            while ((report = reports.poll()) != null)
                tracked.get(report.self()).pairs.put(report.other(), report.collision());
        }

        private void report(ContactSource self, ContactSource other, boolean otherIsA, IContactManifold manifold) {
            if (tracked.containsKey(self))
                reports.add(new Report(self, other, PairCollision.copy(otherIsA, manifold)));
        }

        void reportContacts(CollidableReference a, CollidableReference b, IContactManifold manifold) {
            report(ContactSource.of(a), ContactSource.of(b), false, manifold);
            report(ContactSource.of(b), ContactSource.of(a), true, manifold);
        }

        void reportChildContacts(CollidableReference collidableA, int childIndexA, CollidableReference collidableB, int childIndexB, IContactManifold manifold) {
            ContactSource a = new ContactSource(collidableA, childIndexA), b = new ContactSource(collidableB, childIndexB);
            report(a, b, false, manifold);
            report(b, a, true, manifold);
        }
    }

    private static final class Callbacks implements INarrowPhaseCallbacks {
        private final CollisionTracker tracker;
        private final SpringSettings spring = new SpringSettings(30, 1);

        Callbacks(CollisionTracker tracker) {
            this.tracker = tracker;
        }

        @Override
        public void initialize(Simulation simulation) {
            tracker.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            return true;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(1, 2, spring);
            tracker.reportContacts(pair.a(), pair.b(), manifold);
            return true;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB, ConvexContactManifold manifold) {
            tracker.reportChildContacts(pair.a(), childIndexA, pair.b(), childIndexB, manifold);
            return true;
        }
    }

    private final CollisionTracker tracker = new CollisionTracker();
    private final ContactParticles particles = new ContactParticles();

    @Override
    public String name() {
        return "Collision tracking";
    }

    @Override
    public String controlsText() {
        return "contacts stored by the narrow phase callbacks and compared after the step: a particle per newly touching contact";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 8, -20);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 4, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new Callbacks(tracker), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        BodyHandle listenedBody1 = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 5, 0)), 1, simulation.shapes, new Box(1, 2, 3)));
        tracker.track(ContactSource.of(CollidableReference.ofBody(CollidableMobility.DYNAMIC, listenedBody1)));
        BodyHandle listenedBody2 = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0.5f, 10, 0)), 1, simulation.shapes,
                new Capsule(0.25f, 0.7f)));
        tracker.track(ContactSource.of(CollidableReference.ofBody(CollidableMobility.DYNAMIC, listenedBody2)));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(30, 1, 30))));
        simulation.statics.add(new StaticDescription(new Vector3(0, 3, 15), simulation.shapes.add(new Box(30, 5, 1))));
    }

    /** Runs before each timestep: compares the tracked pairs the previous one left behind. */
    @Override
    public void update(Simulation simulation, float dt) {
        for (Map.Entry<ContactSource, CollisionTracker.TrackedPairs> trackedEntry : tracker.tracked.entrySet()) {
            ContactSource self = trackedEntry.getKey();
            CollisionTracker.TrackedPairs collisions = trackedEntry.getValue();
            for (Map.Entry<ContactSource, PairCollision> pairEntry : collisions.pairs.entrySet()) {
                ContactSource other = pairEntry.getKey();
                PairCollision pair = pairEntry.getValue();
                CollidableReference first = pair.otherIsAInPair() ? other.collidable() : self.collidable();
                PairCollision previous = collisions.previousPairs.get(other);
                for (int i = 0; i < pair.count(); ++i) {
                    // New pairs spawn a particle per contact; continuing pairs only for contacts that just started touching.
                    if (previous == null || (pair.depths()[i] >= 0 && !previous.containsTouchingFeatureId(pair.featureIds()[i])))
                        particles.add(simulation, pair.offsets()[i], pair.normals()[i], first);
                }
            }
        }
        particles.update(dt);
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        particles.draw(shapes);
    }
}
