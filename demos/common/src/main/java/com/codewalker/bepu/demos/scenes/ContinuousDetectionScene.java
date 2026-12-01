package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.ContinuousDetection;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Boxes thrown at the ground at 150 units/s. Port of the box rain of bepu's ContinuousCollisionDetectionDemo (without its
 * spinners): left, a small speculative margin (the boxes sink into the ground before recovering); middle, an unlimited
 * speculative margin; right, a small margin with continuous sweeps.
 */
public final class ContinuousDetectionScene extends DemoScene {
    @Override
    public String name() {
        return "Continuous detection";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 10, 30);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 5, -20);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(120, 1), 1, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)),
                new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        Box shape = new Box(1, 1, 1);
        BodyInertia inertia = shape.computeInertia(1);
        TypedIndex shapeIndex = simulation.shapes.add(shape);
        BodyVelocity velocity = new BodyVelocity(new Vector3(0, -150, 0));
        for (int i = 0; i < 10; ++i) {
            for (int j = 0; j < 10; ++j) {
                simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-37 + 2 * j, 100 + (i + j) * 2, -30 + i * 2)), velocity, inertia,
                        new CollidableDescription(shapeIndex, 0.01f, ContinuousDetection.DISCRETE), new BodyActivityDescription(0.01f)));
                simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(-9 + 2 * j, 100 + (i + j) * 2, -30 + i * 2)), velocity, inertia,
                        new CollidableDescription(shapeIndex, ContinuousDetection.PASSIVE), new BodyActivityDescription(0.01f)));
                simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(17 + 2 * j, 100 + (i + j) * 2, -30 + i * 2)), velocity, inertia,
                        new CollidableDescription(shapeIndex, 0.01f, ContinuousDetection.continuous(1e-3f, 1e-2f)), new BodyActivityDescription(0.01f)));
            }
        }
        simulation.statics.add(new StaticDescription(new Vector3(0, -5, 0), simulation.shapes.add(new Box(300, 10, 300))));
    }
}
