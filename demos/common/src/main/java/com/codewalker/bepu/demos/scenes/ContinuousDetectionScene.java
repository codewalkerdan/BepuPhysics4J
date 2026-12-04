package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.ConstraintHandle;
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
import com.codewalker.bepu.physics.constraints.AngularAxisMotor;
import com.codewalker.bepu.physics.constraints.Hinge;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.OneBodyLinearServo;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Port of bepu's ContinuousCollisionDetectionDemo. Boxes thrown at the ground at 150 units/s: left, a small speculative
 * margin (the boxes sink into the ground before recovering); middle, an unlimited speculative margin; right, a small
 * margin with continuous sweeps. In front, two pairs of thin blades spinning at 53 and 59 rad/s are swept back and forth
 * into each other: the left pair relies on speculative contacts only (passive, margin capped at 0.2), the right pair
 * uses continuous sweeps (1e-4 thresholds) with the same small margin.
 */
public final class ContinuousDetectionScene extends DemoScene {
    private ConstraintHandle spinnerMotorDefaultA, spinnerMotorDefaultB, spinnerMotorSweepA, spinnerMotorSweepB;
    private double time;
    private final OneBodyLinearServo servo = new OneBodyLinearServo(new Vector3(), new Vector3(), new SpringSettings(30, 1), ServoSettings.createDefault());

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

    /** A heavy base held by a servo, with a blade hinged in front of it and driven by an angular motor; returns the servo. */
    private static ConstraintHandle buildSpinner(Simulation simulation, Vector3 initialPosition, float rotationSpeed, float maximumSpeculativeMargin,
                                                 ContinuousDetection continuity) {
        BodyInertia baseInertia = new BodyInertia();
        baseInertia.inverseMass = 1e-2f;
        BodyHandle spinnerBase = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(initialPosition), baseInertia,
                new CollidableDescription(simulation.shapes.add(new Box(2, 2, 2))), new BodyActivityDescription(0.01f)));
        Box bladeShape = new Box(5, 0.01f, 1);
        BodyHandle spinnerBlade = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(initialPosition), bladeShape.computeInertia(1),
                new CollidableDescription(simulation.shapes.add(bladeShape), maximumSpeculativeMargin, continuity), new BodyActivityDescription(0.01f)));
        simulation.solver.add(spinnerBase, spinnerBlade, new Hinge(new Vector3(), new Vector3(0, 0, 1), new Vector3(0, 0, -3), new Vector3(0, 0, 1),
                new SpringSettings(30, 1)));
        simulation.solver.add(spinnerBase, spinnerBlade, new AngularAxisMotor(new Vector3(0, 0, 1), rotationSpeed, new MotorSettings(10, 1e-4f)));
        return simulation.solver.add(spinnerBase, new OneBodyLinearServo(new Vector3(), new Vector3(), new SpringSettings(30, 1), ServoSettings.createDefault()));
    }

    @Override
    public void initialize(Simulation simulation) {
        time = 0;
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
        // Slightly different spin speeds keep the blades from synchronizing and missing each other.
        spinnerMotorDefaultA = buildSpinner(simulation, new Vector3(-20, 14, 0), 53, 0.2f, ContinuousDetection.PASSIVE);
        spinnerMotorDefaultB = buildSpinner(simulation, new Vector3(-10, 14, 0), 59, 0.2f, ContinuousDetection.PASSIVE);
        ContinuousDetection continuous = ContinuousDetection.continuous(1e-4f, 1e-4f);
        spinnerMotorSweepA = buildSpinner(simulation, new Vector3(10, 14, 0), 53, 0.2f, continuous);
        spinnerMotorSweepB = buildSpinner(simulation, new Vector3(20, 14, 0), 59, 0.2f, continuous);
        simulation.statics.add(new StaticDescription(new Vector3(0, -5, 0), simulation.shapes.add(new Box(300, 10, 300))));
    }

    @Override
    public void update(Simulation simulation, float dt) {
        // Scoot the spinners towards and away from each other.
        float offset = 3.5f * (float) StrictMath.sin(time);
        setServoTarget(simulation, spinnerMotorDefaultA, -20 - offset);
        setServoTarget(simulation, spinnerMotorDefaultB, -10 + offset);
        setServoTarget(simulation, spinnerMotorSweepA, 10 - offset);
        setServoTarget(simulation, spinnerMotorSweepB, 20 + offset);
        time += dt;
    }

    private void setServoTarget(Simulation simulation, ConstraintHandle handle, float x) {
        servo.target.set(x, 10, -5);
        simulation.solver.applyDescription(handle, servo);
    }
}
