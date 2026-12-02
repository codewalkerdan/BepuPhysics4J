package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.DistanceLimit;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Symmetric3x3;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Heavy wrecking balls hanging from light ropes, at a low solver rate (8 iterations, no substepping). From left to right:
 * naive with a 5:1 mass ratio; naive with 100:1; softer constraints; a 20x heavier rope; a 5x heavier rope with 25x
 * inertia; ropes with no lever arm; no lever arm plus a direct "cheat" constraint from the anchor to the ball; and, far
 * up on the right, a 100 link rope with extra skip constraints. Even with a poor configuration, a good body and
 * constraint setup can hold extreme mass ratios. Port of bepu's RopeStabilityDemo.
 */
public final class RopeStabilityScene extends DemoScene {
    @Override
    public String name() {
        return "Rope stability (mass ratios)";
    }

    @Override
    public String controlsText() {
        return "left to right: naive 5:1, naive 100:1, softer, 20x rope mass, 5x mass + 25x inertia, no lever arm, cheat constraint, skip constraints";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 25, 80);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 25, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(new SpringSettings(30, 1), 20, 1), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)),
                new SolveDescription(8, 1));
    }

    /** A vertical line of spheres; the first is kinematic (zero inertia) and anchors the rope. */
    static BodyHandle[] buildRopeBodies(Simulation simulation, Vector3 start, int bodyCount, float bodySize, float bodySpacing, float massPerBody,
                                        float inverseInertiaScale) {
        BodyHandle[] handles = new BodyHandle[bodyCount + 1];
        Sphere ropeShape = new Sphere(bodySize);
        BodyInertia ropeInertia = ropeShape.computeInertia(massPerBody);
        Symmetric3x3.scale(ropeInertia.inverseInertiaTensor, inverseInertiaScale, ropeInertia.inverseInertiaTensor);
        TypedIndex ropeShapeIndex = simulation.shapes.add(ropeShape);
        for (int linkIndex = 0; linkIndex < bodyCount + 1; ++linkIndex) {
            BodyDescription description = BodyDescription.createDynamic(new RigidPose(start.copy().add(0, -linkIndex * (bodySpacing + 2 * bodySize), 0)),
                    linkIndex == 0 ? new BodyInertia() : ropeInertia, new CollidableDescription(ropeShapeIndex), new BodyActivityDescription(0.01f));
            handles[linkIndex] = simulation.bodies.add(description);
        }
        return handles;
    }

    static BodyHandle[] buildRope(Simulation simulation, Vector3 start, int bodyCount, float bodySize, float bodySpacing, float constraintOffsetLength,
                                  float massPerBody, float inverseInertiaScale, SpringSettings springSettings) {
        BodyHandle[] handles = buildRopeBodies(simulation, start, bodyCount, bodySize, bodySpacing, massPerBody, inverseInertiaScale);
        float maximumDistance = 2 * bodySize + bodySpacing - 2 * constraintOffsetLength;
        for (int i = 0; i < handles.length - 1; ++i)
            simulation.solver.add(handles[i], handles[i + 1], new DistanceLimit(new Vector3(0, -constraintOffsetLength, 0), new Vector3(0, constraintOffsetLength, 0),
                    maximumDistance * 0.1f, maximumDistance, springSettings));
        return handles;
    }

    static BodyHandle createWreckingBall(Simulation simulation, BodyHandle[] bodyHandles, float ropeBodyRadius, float bodySpacing, float wreckingBallRadius,
                                         BodyInertia wreckingBallInertia, TypedIndex wreckingBallShapeIndex) {
        Vector3 lastPosition = simulation.bodies.getBodyReference(bodyHandles[bodyHandles.length - 1]).getPose().position;
        Vector3 wreckingBallPosition = lastPosition.copy().add(0, -(ropeBodyRadius + bodySpacing + wreckingBallRadius), 0);
        BodyDescription description = BodyDescription.createDynamic(new RigidPose(wreckingBallPosition), wreckingBallInertia,
                new CollidableDescription(wreckingBallShapeIndex), new BodyActivityDescription(0.01f));
        description.velocity.linear.set(-10, 0, 0);
        return simulation.bodies.add(description);
    }

    static BodyHandle attachWreckingBall(Simulation simulation, BodyHandle[] bodyHandles, float ropeBodyRadius, float bodySpacing, float constraintOffsetLength,
                                         float wreckingBallRadius, BodyInertia wreckingBallInertia, TypedIndex wreckingBallShapeIndex, SpringSettings springSettings) {
        BodyHandle wreckingBall = createWreckingBall(simulation, bodyHandles, ropeBodyRadius, bodySpacing, wreckingBallRadius, wreckingBallInertia, wreckingBallShapeIndex);
        float maximumDistance = bodySpacing + ropeBodyRadius - constraintOffsetLength;
        simulation.solver.add(bodyHandles[bodyHandles.length - 1], wreckingBall, new DistanceLimit(new Vector3(0, -constraintOffsetLength, 0),
                new Vector3(0, wreckingBallRadius, 0), maximumDistance * 0.1f, maximumDistance, springSettings));
        return wreckingBall;
    }

    private static float distance(Simulation simulation, BodyHandle a, BodyHandle b, Vector3 offsetB) {
        Vector3 positionA = simulation.bodies.getBodyReference(a).getPose().position;
        Vector3 positionB = simulation.bodies.getBodyReference(b).getPose().position.copy().add(offsetB);
        return Vector3.distance(positionA, positionB);
    }

    @Override
    public void initialize(Simulation simulation) {
        Sphere smallWreckingBall = new Sphere(1);
        BodyInertia smallWreckingBallInertia = smallWreckingBall.computeInertia(5);
        TypedIndex smallWreckingBallIndex = simulation.shapes.add(smallWreckingBall);
        Sphere bigWreckingBall = new Sphere(3);
        BodyInertia bigWreckingBallInertia = bigWreckingBall.computeInertia(100);
        TypedIndex bigWreckingBallIndex = simulation.shapes.add(bigWreckingBall);
        float bodySpacing = 0.3f, bodyRadius = 0.5f;
        SpringSettings stiff = new SpringSettings(30, 1);

        // Naive, 5:1 mass ratio.
        BodyHandle[] rope = buildRope(simulation, new Vector3(-55, 35, 0), 12, bodyRadius, bodySpacing, bodyRadius, 1, 1, stiff);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, bodyRadius, smallWreckingBall.radius, smallWreckingBallInertia, smallWreckingBallIndex, stiff);
        // Naive, 100:1 mass ratio.
        rope = buildRope(simulation, new Vector3(-35, 35, 0), 12, bodyRadius, bodySpacing, bodyRadius, 1, 1, stiff);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, bodyRadius, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, stiff);
        // Softer constraints.
        SpringSettings soft = new SpringSettings(3, 1);
        rope = buildRope(simulation, new Vector3(-15, 35, 0), 12, bodyRadius, bodySpacing, bodyRadius, 1, 1, soft);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, bodyRadius, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, soft);
        // 20x rope mass boost.
        rope = buildRope(simulation, new Vector3(-5, 35, 0), 12, bodyRadius, bodySpacing, bodyRadius, 20, 1, stiff);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, bodyRadius, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, stiff);
        // 5x rope mass boost, 25x rope inertia boost.
        rope = buildRope(simulation, new Vector3(5, 35, 0), 12, bodyRadius, bodySpacing, bodyRadius, 5, 0.2f, stiff);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, bodyRadius, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, stiff);
        // 0 lever arm.
        rope = buildRope(simulation, new Vector3(15, 35, 0), 12, bodyRadius, bodySpacing, 0, 1, 0, stiff);
        attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, 0, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, stiff);
        // 0 lever arm plus a direct cheat constraint from the anchor to the ball.
        rope = buildRope(simulation, new Vector3(25, 35, 0), 12, bodyRadius, bodySpacing, 0, 1, 0, stiff);
        BodyHandle ball = attachWreckingBall(simulation, rope, bodyRadius, bodySpacing, 0, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex, stiff);
        Vector3 connectionOffset = new Vector3(0, bigWreckingBall.radius, 0);
        simulation.solver.add(rope[0], ball, new DistanceLimit(new Vector3(), connectionOffset, 0.01f, distance(simulation, rope[0], ball, connectionOffset), stiff));

        // 100:1 mass ratio on a long rope, where each body is also constrained to the next 3 after its neighbor.
        rope = buildRopeBodies(simulation, new Vector3(35, 140, 0), 100, bodyRadius, bodySpacing, 1, 0);
        int constraintsPerBody = 4;
        for (int i = 0; i < rope.length - 1; ++i) {
            for (int j = 1; j <= constraintsPerBody && i + j < rope.length; ++j)
                simulation.solver.add(rope[i], rope[i + j], new DistanceLimit(new Vector3(), new Vector3(), 0.01f, distance(simulation, rope[i], rope[i + j], new Vector3()), stiff));
        }
        ball = createWreckingBall(simulation, rope, bodyRadius, bodySpacing, bigWreckingBall.radius, bigWreckingBallInertia, bigWreckingBallIndex);
        for (int i = 1; i <= constraintsPerBody; ++i) {
            BodyHandle target = rope[rope.length - i];
            simulation.solver.add(target, ball, new DistanceLimit(new Vector3(), connectionOffset, 0.01f, distance(simulation, target, ball, connectionOffset), stiff));
        }

        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(200, 1, 200))));
        simulation.statics.add(new StaticDescription(new Vector3(100, 70, 0), Quaternion.createFromAxisAngle(Vector3.unitX(), (float) Math.PI * 0.5f),
                simulation.shapes.add(new Capsule(8, 64))));
    }
}
