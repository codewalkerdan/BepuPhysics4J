package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.DistanceLimit;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

/**
 * A spinning 10000:1 wrecking ball hanging from four 130 link ropes, which twist around each other into a braid.
 * Frictionless contacts with 60 substeps keep the ropes from passing through each other. Port of bepu's RopeTwistDemo.
 */
public final class RopeTwistScene extends DemoScene {
    private final CollidableProperty<RopeNarrowPhaseCallbacks.RopeFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Rope twist";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 20, 20);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 20, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new RopeNarrowPhaseCallbacks(filters, new PairMaterialProperties(0, Float.MAX_VALUE, new SpringSettings(1200, 1))),
                new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(1, 60));
    }

    @Override
    public void initialize(Simulation simulation) {
        int ropeCount = 4;
        Vector3 startLocation = new Vector3(0, 30, 0);
        Sphere bigWreckingBall = new Sphere(3);
        float ropeBodySpacing = -0.1f, ropeBodyRadius = 0.1f;
        int ropeBodyCount = 130;
        Vector3 wreckingBallPosition = startLocation.copy().add(0, -(ropeBodyRadius + (ropeBodyRadius * 2 + ropeBodySpacing) * ropeBodyCount + bigWreckingBall.radius), 0);
        BodyHandle wreckingBall = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(wreckingBallPosition), bigWreckingBall.computeInertia(10000),
                new CollidableDescription(simulation.shapes.add(bigWreckingBall)), new BodyActivityDescription(0.01f)));
        simulation.bodies.getBodyReference(wreckingBall).getVelocity().angular.set(0, 20, 0);
        filters.set(wreckingBall, new RopeNarrowPhaseCallbacks.RopeFilter((short) 16384, (short) ropeBodyCount));

        SpringSettings springSettings = new SpringSettings(600, 100);
        for (int ropeIndex = 0; ropeIndex < ropeCount; ++ropeIndex) {
            float angle = ropeIndex * (float) Math.PI * 2 / ropeCount;
            Vector3 horizontalOffset = new Vector3((float) StrictMath.sin(angle), 0, (float) StrictMath.cos(angle));
            BodyHandle[] rope = RopeStabilityScene.buildRopeBodies(simulation, startLocation.copy().add(horizontalOffset), ropeBodyCount, ropeBodyRadius,
                    ropeBodySpacing, 1, 0);
            for (int i = 0; i < rope.length; ++i)
                filters.set(rope[i], new RopeNarrowPhaseCallbacks.RopeFilter((short) ropeIndex, (short) i));
            for (int i = 0; i < rope.length - 1; ++i) {
                float maximumDistance = Vector3.distance(simulation.bodies.getBodyReference(rope[i]).getPose().position,
                        simulation.bodies.getBodyReference(rope[i + 1]).getPose().position);
                simulation.solver.add(rope[i], rope[i + 1], new DistanceLimit(new Vector3(), new Vector3(), 0.01f, maximumDistance, springSettings));
            }
            Vector3 connectionOffset = horizontalOffset.copy().add(0, bigWreckingBall.radius, 0);
            Vector3 ropeConnectionToBall = simulation.bodies.getBodyReference(wreckingBall).getPose().position.copy().add(connectionOffset);
            BodyHandle last = rope[rope.length - 1];
            float maximumDistance = Vector3.distance(simulation.bodies.getBodyReference(last).getPose().position, ropeConnectionToBall);
            simulation.solver.add(last, wreckingBall, new DistanceLimit(new Vector3(), connectionOffset, 0.01f, maximumDistance, springSettings));
        }
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(200, 1, 200))));
    }
}
