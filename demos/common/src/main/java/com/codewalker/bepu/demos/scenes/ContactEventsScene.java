package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;


/**
 * A box and a capsule fall onto the ground and into a wall; every contact they gain spawns a green particle that
 * drifts along the contact normal. The events come from {@link ContactEvents}, built on the narrow phase callbacks.
 * Port of bepu's ContactEventsDemo.
 */
public final class ContactEventsScene extends DemoScene {
    private final ContactEvents events = new ContactEvents();
    private final ContactParticles particles = new ContactParticles();

    /** Bepu's ContactEventCallbacks: every pair collides with the same material and is reported to the events. */
    private static final class Callbacks implements INarrowPhaseCallbacks {
        private final ContactEvents events;
        private final SpringSettings spring = new SpringSettings(30, 1);

        Callbacks(ContactEvents events) {
            this.events = events;
        }

        @Override
        public void initialize(Simulation simulation) {
            events.initialize(simulation);
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidableReference a, CollidableReference b, FloatRef speculativeMargin) {
            return true;
        }

        @Override
        public boolean allowContactGeneration(int workerIndex, CollidablePair pair, int childIndexA, int childIndexB) {
            return true;
        }

        @Override
        public boolean configureContactManifold(int workerIndex, CollidablePair pair, IContactManifold manifold, PairMaterialProperties pairMaterial) {
            pairMaterial.set(1, 2, spring);
            events.handleManifold(workerIndex, pair, manifold);
            return true;
        }
    }

    @Override
    public String name() {
        return "Contact events";
    }

    @Override
    public String controlsText() {
        return "events built on the narrow phase callbacks; a green particle spawns whenever a contact is added";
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
        return Simulation.create(new Callbacks(events), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        ContactEvents.Handler handler = new ContactEvents.Handler() {
            @Override
            public void onContactAdded(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, Vector3 contactOffset, Vector3 contactNormal,
                                       float depth, int featureId, int contactIndex, int workerIndex) {
                particles.add(simulation, contactOffset, contactNormal, pair.a());
            }
        };
        BodyHandle listenedBody1 = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 5, 0)), 1, simulation.shapes, new Box(1, 2, 3)));
        events.register(CollidableReference.ofBody(CollidableMobility.DYNAMIC, listenedBody1), handler);
        BodyHandle listenedBody2 = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0.5f, 10, 0)), 1, simulation.shapes,
                new Capsule(0.25f, 0.7f)));
        events.register(CollidableReference.ofBody(CollidableMobility.DYNAMIC, listenedBody2), handler);
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(30, 1, 30))));
        simulation.statics.add(new StaticDescription(new Vector3(0, 3, 15), simulation.shapes.add(new Box(30, 5, 1))));
    }

    /** Runs before each timestep, so after the previous one: flush its events, then age the particles. */
    @Override
    public void update(Simulation simulation, float dt) {
        events.flush();
        particles.update(dt);
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        particles.draw(shapes);
    }
}
