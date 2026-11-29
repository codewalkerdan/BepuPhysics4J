package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.*;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/** Rope bridge, motorized windmill, hanging chain and a servo-driven elevator, all built from joints. */
public final class JointsScene extends DemoScene {
    private static final SpringSettings JOINT_SPRING = new SpringSettings(30, 1);
    private ConstraintHandle elevatorServo;
    private float time;

    @Override
    public String name() {
        return "Joints (bridge, windmill, chain, elevator)";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 14, 24);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 4, -2);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(4, 4));
    }

    private static BodyHandle anchor(Simulation simulation, Vector3 position) {
        // Invisible kinematic body: joints need a body on both sides.
        return simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(position), null, new BodyActivityDescription(0.01f)));
    }

    private static BodyHandle dynamicBox(Simulation simulation, TypedIndex shape, Box box, float mass, RigidPose pose) {
        return simulation.bodies.add(BodyDescription.createDynamic(pose, box.computeInertia(mass), new CollidableDescription(shape, 0.1f), BodyDescription.getDefaultActivity(box)));
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(200, 1, 200))));
        buildBridge(simulation, new Vector3(-12, 5, 0));
        buildWindmill(simulation, new Vector3(6, 7, -4));
        buildChain(simulation, new Vector3(12, 12, 2));
        buildElevator(simulation, new Vector3(-4, 0, -8));
    }

    private void buildBridge(Simulation simulation, Vector3 start) {
        Box plank = new Box(1, 0.2f, 3);
        TypedIndex plankShape = simulation.shapes.add(plank);
        final int plankCount = 16;
        final float spacing = 1.25f; // Gaps between the planks keep contacts from fighting the joints.
        float halfReach = spacing / 2;
        BodyHandle previous = anchor(simulation, start);
        float previousReach = halfReach; // The anchor sits one spacing before the first plank.
        for (int i = 0; i < plankCount; ++i) {
            Vector3 position = new Vector3(start.x + (i + 1) * spacing, start.y, start.z);
            BodyHandle current = dynamicBox(simulation, plankShape, plank, 1, new RigidPose(position));
            for (float z = -1.3f; z <= 1.3f; z += 2.6f)
                simulation.solver.add(previous, current, new BallSocket(new Vector3(previousReach, 0, z), new Vector3(-halfReach, 0, z), JOINT_SPRING));
            previous = current;
            previousReach = halfReach;
        }
        BodyHandle end = anchor(simulation, new Vector3(start.x + (plankCount + 1) * spacing, start.y, start.z));
        for (float z = -1.3f; z <= 1.3f; z += 2.6f)
            simulation.solver.add(previous, end, new BallSocket(new Vector3(halfReach, 0, z), new Vector3(-halfReach, 0, z), JOINT_SPRING));
        // Something to carry.
        Box crate = new Box(0.8f, 0.8f, 0.8f);
        TypedIndex crateShape = simulation.shapes.add(crate);
        for (int i = 0; i < 6; ++i)
            dynamicBox(simulation, crateShape, crate, 0.5f, new RigidPose(new Vector3(start.x + 4 + i * 1.8f, start.y + 2 + i * 0.5f, (i % 2) * 0.6f - 0.3f)));
    }

    private void buildWindmill(Simulation simulation, Vector3 hub) {
        BodyHandle tower = anchor(simulation, hub);
        Box blade = new Box(9, 0.3f, 0.6f);
        TypedIndex bladeShape = simulation.shapes.add(blade);
        BodyHandle rotor = dynamicBox(simulation, bladeShape, blade, 3, new RigidPose(new Vector3(hub)));
        simulation.solver.add(tower, rotor, new Hinge(new Vector3(), new Vector3(0, 0, 1), new Vector3(), new Vector3(0, 0, 1), JOINT_SPRING));
        // The rotor spins at -1 rad/s around z relative to the static tower (AngularAxisMotor drives wA - wB).
        simulation.solver.add(tower, rotor, new AngularAxisMotor(new Vector3(0, 0, 1), 1, new MotorSettings(200, 1e-3f)));
        // A second blade welded across the first.
        BodyHandle crossBlade = dynamicBox(simulation, bladeShape, blade, 3,
                new RigidPose(new Vector3(hub.x, hub.y, hub.z + 0.7f), Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2)));
        simulation.solver.add(rotor, crossBlade, new Weld(new Vector3(0, 0, 0.7f), Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), (float) Math.PI / 2), JOINT_SPRING));
    }

    private void buildChain(Simulation simulation, Vector3 top) {
        Sphere link = new Sphere(0.3f);
        TypedIndex linkShape = simulation.shapes.add(link);
        BodyHandle previous = anchor(simulation, top);
        for (int i = 0; i < 14; ++i) {
            // Start horizontal so the chain swings down.
            Vector3 position = new Vector3(top.x - (i + 1) * 0.7f, top.y, top.z);
            BodyHandle current = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position), link.computeInertia(0.3f),
                    new CollidableDescription(linkShape, 0.1f), new BodyActivityDescription(0.01f)));
            // A distance limit gives a slack rope rather than a rigid rod.
            simulation.solver.add(previous, current, new DistanceLimit(new Vector3(), new Vector3(), 0.1f, 0.7f, JOINT_SPRING));
            previous = current;
        }
        Box weight = new Box(1, 1, 1);
        BodyHandle end = dynamicBox(simulation, simulation.shapes.add(weight), weight, 3, new RigidPose(new Vector3(top.x - 14 * 0.7f - 0.9f, top.y, top.z)));
        simulation.solver.add(previous, end, new BallSocket(new Vector3(), new Vector3(0.9f, 0, 0), JOINT_SPRING));
    }

    private void buildElevator(Simulation simulation, Vector3 base) {
        BodyHandle shaft = anchor(simulation, base);
        Box platform = new Box(3, 0.3f, 3);
        BodyHandle body = dynamicBox(simulation, simulation.shapes.add(platform), platform, 5, new RigidPose(new Vector3(base.x, base.y + 1, base.z)));
        // Keep the platform on a vertical line, level, and drive its height with a servo.
        simulation.solver.add(shaft, body, new PointOnLineServo(new Vector3(), new Vector3(), new Vector3(0, 1, 0), JOINT_SPRING, ServoSettings.createDefault()));
        simulation.solver.add(shaft, body, new AngularServo(Quaternion.identity(), JOINT_SPRING, ServoSettings.createDefault()));
        elevatorServo = simulation.solver.add(shaft, body, new LinearAxisServo(new Vector3(), new Vector3(), new Vector3(0, 1, 0), 1,
                new SpringSettings(4, 1), new ServoSettings(2, 0, 500)));
        Box cargo = new Box(0.7f, 0.7f, 0.7f);
        TypedIndex cargoShape = simulation.shapes.add(cargo);
        for (int i = 0; i < 3; ++i)
            dynamicBox(simulation, cargoShape, cargo, 0.5f, new RigidPose(new Vector3(base.x - 0.8f + i * 0.8f, base.y + 1.6f + i * 0.8f, base.z)));
    }

    @Override
    public void update(Simulation simulation, float dt) {
        time += dt;
        // Move the elevator between 1 and 6 units every 8 seconds; changing the description wakes it if asleep.
        float target = ((int) (time / 8) % 2 == 0) ? 1 : 6;
        LinearAxisServo servo = simulation.solver.getDescription(elevatorServo, new LinearAxisServo());
        if (servo.targetOffset != target) {
            servo.targetOffset = target;
            simulation.solver.applyDescription(elevatorServo, servo);
        }
    }
}
