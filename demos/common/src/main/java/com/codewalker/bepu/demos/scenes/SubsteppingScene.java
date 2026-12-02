package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.AngularAxisMotor;
import com.codewalker.bepu.physics.constraints.Hinge;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Substepping: the solver runs 48 mini timesteps (with 2 velocity iterations each) per call to timestep, which keeps
 * extreme mass ratios and difficult articulations stable cheaply: a 10000:1 wrecking ball on a rope, a 10000:1 block on a
 * twisted stack, and stiff motorized chains with long lever arms. Z/X change the substep count, O/P the velocity
 * iteration count. Port of bepu's SubsteppingDemo.
 */
public final class SubsteppingScene extends DemoScene {
    private Simulation simulation;

    @Override
    public String name() {
        return "Substepping";
    }

    @Override
    public String controlsText() {
        return String.format("substeps %d (Z/X), velocity iterations %d (O/P)", simulation.solver.getSubstepCount(), simulation.solver.getVelocityIterationCount());
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 25, 80);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 20, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(640, 480), Float.MAX_VALUE, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)),
                new SolveDescription(2, 48));
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        {
            // 10000:1 wrecking ball on a rope.
            float bodySpacing = 0.3f, bodyRadius = 0.5f;
            SpringSettings springSettings = new SpringSettings(480, 480);
            BodyHandle[] rope = RopeStabilityScene.buildRope(simulation, new Vector3(15, 40, 0), 12, bodyRadius, bodySpacing, 0, 1, 0, springSettings);
            Sphere bigWreckingBall = new Sphere(5);
            RopeStabilityScene.attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, 0, bigWreckingBall.radius, bigWreckingBall.computeInertia(10000),
                    simulation.shapes.add(bigWreckingBall), springSettings);
        }
        {
            // 10000:1 block on a twisted stack.
            Box boxShape = new Box(4, 0.5f, 6);
            BodyDescription boxDescription = BodyDescription.createDynamic(new RigidPose(), boxShape.computeInertia(1), new CollidableDescription(simulation.shapes.add(boxShape)),
                    new BodyActivityDescription(0.01f));
            for (int i = 0; i < 20; ++i) {
                boxDescription.pose.position.set(0, 0.5f + boxShape.getHeight() * (i + 0.5f), 0);
                Quaternion.createFromAxisAngle(Vector3.unitY(), (float) Math.PI * 0.05f * i, boxDescription.pose.orientation);
                simulation.bodies.add(boxDescription);
            }
            Box topBlockShape = new Box(8, 2, 8);
            simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(boxDescription.pose.position.copy().add(0, boxShape.halfHeight + 1, 0)),
                    topBlockShape.computeInertia(10000), new CollidableDescription(simulation.shapes.add(topBlockShape)), new BodyActivityDescription(0.01f)));
        }
        {
            // High stiffness, long lever arm motorized chains.
            Vector3 basePosition = new Vector3(-20, 20, 0);
            Box boxShape = new Box(0.5f, 0.5f, 3);
            TypedIndex boxShapeIndex = simulation.shapes.add(boxShape);
            BodyDescription linkDescription = BodyDescription.createDynamic(new RigidPose(), boxShape.computeInertia(1), new CollidableDescription(boxShapeIndex),
                    new BodyActivityDescription(0.01f));
            Vector3 offset = new Vector3(boxShape.getWidth() * 1.05f, 0, boxShape.getLength() - boxShape.getWidth());
            Vector3 halfOffset = offset.copy().scale(0.5f), negativeHalfOffset = offset.copy().scale(-0.5f);
            for (int chainIndex = 0; chainIndex < 4; ++chainIndex) {
                linkDescription.pose.position.set(basePosition).add(0, 0, chainIndex * 15);
                BodyHandle previousLink = simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(linkDescription.pose.position.copy()),
                        new CollidableDescription(boxShapeIndex), new BodyActivityDescription(0.01f)));
                for (int linkIndex = 0; linkIndex < 8; ++linkIndex) {
                    linkDescription.pose.position.add(offset);
                    BodyHandle link = simulation.bodies.add(linkDescription);
                    simulation.solver.add(previousLink, link, new Hinge(halfOffset, Vector3.unitX(), negativeHalfOffset, Vector3.unitX(), new SpringSettings(640, 1)));
                    simulation.solver.add(previousLink, link, new AngularAxisMotor(Vector3.unitX(), 0.25f, new MotorSettings(Float.MAX_VALUE, 0.00001f)));
                    previousLink = link;
                }
            }
        }
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(200, 1, 200))));
    }

    @Override
    public boolean keyPressed(char key) {
        int substepCountChange = (int) Math.max(1f, simulation.solver.getSubstepCount() * 0.25f);
        int iterationCountChange = (int) Math.max(1f, simulation.solver.getVelocityIterationCount() * 0.25f);
        switch (key) {
            case 'Z' -> simulation.solver.setSubstepCount(Math.max(1, simulation.solver.getSubstepCount() - substepCountChange));
            case 'X' -> simulation.solver.setSubstepCount(Math.min(512, simulation.solver.getSubstepCount() + substepCountChange));
            case 'O' -> simulation.solver.setVelocityIterationCount(Math.max(1, simulation.solver.getVelocityIterationCount() - iterationCountChange));
            case 'P' -> simulation.solver.setVelocityIterationCount(Math.min(512, simulation.solver.getVelocityIterationCount() + iterationCountChange));
            default -> {
                return false;
            }
        }
        awakenAllBodies(simulation);
        return true;
    }
}
