package com.codewalker.bepu.physics;

import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.constraints.*;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Behavioral tests for the joint, servo, motor and limit constraints. */
class ConstraintTest {
    static final SpringSettings STIFF = new SpringSettings(30, 1);
    static final Vector3 NO_GRAVITY = new Vector3();

    static BodyHandle dynamicBox(Simulation simulation, Vector3 position) {
        return dynamicBox(simulation, position, Quaternion.identity());
    }

    static BodyHandle dynamicBox(Simulation simulation, Vector3 position, Quaternion orientation) {
        // No collidable shape: joint tests should not be affected by contacts.
        BodyInertia inertia = new Box(1, 1, 1).computeInertia(1);
        return simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position, orientation), inertia, null, new BodyActivityDescription(-1)));
    }

    static BodyHandle kinematicAnchor(Simulation simulation, Vector3 position) {
        return simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(position), null, new BodyActivityDescription(-1)));
    }

    static void step(Simulation simulation, int count) {
        for (int i = 0; i < count; ++i)
            simulation.timestep(1 / 60f);
    }

    static BodyReference body(Simulation simulation, BodyHandle handle) {
        return simulation.bodies.getBodyReference(handle);
    }

    /** World position of a local point on a body. */
    static Vector3 worldPoint(Simulation simulation, BodyHandle handle, Vector3 local) {
        return RigidPose.transform(local, body(simulation, handle).getPose(), new Vector3());
    }

    static Vector3 axis(Simulation simulation, BodyHandle handle, Vector3 local) {
        return Quaternion.transform(local, body(simulation, handle).getPose().orientation, new Vector3());
    }

    static void assertFinite(Simulation simulation, BodyHandle... handles) {
        for (BodyHandle h : handles) {
            BodyReference b = body(simulation, h);
            assertTrue(b.getPose().position.isFinite() && b.getPose().orientation.isFinite(), "pose not finite: " + b.getPose());
            assertTrue(b.getVelocity().linear.isFinite() && b.getVelocity().angular.isFinite(), "velocity not finite");
        }
    }

    @Test
    void ballSocketPendulumKeepsAnchorTogether() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3(0, 10, 0));
        BodyHandle bob = dynamicBox(simulation, new Vector3(3, 10, 0));
        simulation.solver.add(anchor, bob, new BallSocket(new Vector3(), new Vector3(-3, 0, 0), STIFF));
        float lowest = Float.MAX_VALUE;
        for (int i = 0; i < 240; ++i) {
            step(simulation, 1);
            Vector3 attachment = worldPoint(simulation, bob, new Vector3(-3, 0, 0));
            assertEquals(0, Vector3.distance(attachment, new Vector3(0, 10, 0)), 0.05f, "frame " + i);
            lowest = Math.min(lowest, body(simulation, bob).getPose().position.y);
        }
        assertTrue(lowest < 7.5f, "pendulum should swing down: " + lowest);
        assertFinite(simulation, bob);
    }

    @Test
    void chainOfBallSocketsHangsBelowAnchor() {
        Simulation simulation = TestCallbacks.create(8, 2);
        BodyHandle previous = kinematicAnchor(simulation, new Vector3(0, 20, 0));
        BodyHandle[] links = new BodyHandle[10];
        for (int i = 0; i < links.length; ++i) {
            links[i] = dynamicBox(simulation, new Vector3(i + 1, 20, 0));
            simulation.solver.add(previous, links[i], new BallSocket(new Vector3(i == 0 ? 0 : 0.5f, 0, 0), new Vector3(-0.5f, 0, 0), STIFF));
            previous = links[i];
        }
        // The chain swings with little damping (and chaotically), so check where it goes over time rather than one snapshot.
        float lowest = Float.MAX_VALUE, heightSum = 0;
        for (int i = 0; i < 900; ++i) {
            step(simulation, 1);
            float y = body(simulation, links[9]).getPose().position.y;
            lowest = Math.min(lowest, y);
            if (i >= 300)
                heightSum += y;
        }
        float averageHeight = heightSum / 600;
        assertTrue(lowest < 11, "chain should swing down to hang below the anchor: " + lowest);
        assertTrue(averageHeight < 15, "chain should stay well below the anchor: " + averageHeight);
        // The joints stay connected.
        for (int i = 1; i < links.length; ++i) {
            Vector3 a = worldPoint(simulation, links[i - 1], new Vector3(0.5f, 0, 0));
            Vector3 b = worldPoint(simulation, links[i], new Vector3(-0.5f, 0, 0));
            assertEquals(0, Vector3.distance(a, b), 0.05f, "joint " + i);
        }
    }

    @Test
    void weldHoldsRelativePose() {
        Simulation simulation = TestCallbacks.create(8, 1);
        Quaternion relative = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), 0.5f);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3(0, 10, 0));
        BodyHandle welded = dynamicBox(simulation, new Vector3(2, 10, 0), relative);
        simulation.solver.add(anchor, welded, new Weld(new Vector3(2, 0, 0), relative, STIFF));
        step(simulation, 300);
        BodyReference b = body(simulation, welded);
        // Gravity sags it slightly; a stiff weld keeps it close.
        assertEquals(0, Vector3.distance(b.getPose().position, new Vector3(2, 10, 0)), 0.05f);
        assertEquals(1, Math.abs(Quaternion.dot(b.getPose().orientation, relative)), 1e-3f);
        assertTrue(b.getVelocity().linear.length() < 0.05f);
    }

    @Test
    void weldedPairFallsAsOneRigidBody() {
        Simulation simulation = TestCallbacks.create(8, 1);
        TypedIndex ground = simulation.shapes.add(new Box(100, 1, 100));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), ground));
        BodyHandle a = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 3, 0)), 1, simulation.shapes, new Box(1, 1, 1)));
        BodyHandle b = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(1.5f, 3, 0)), 1, simulation.shapes, new Box(1, 1, 1)));
        simulation.solver.add(a, b, new Weld(new Vector3(1.5f, 0, 0), Quaternion.identity(), STIFF));
        step(simulation, 300);
        Vector3 pa = body(simulation, a).getPose().position, pb = body(simulation, b).getPose().position;
        assertEquals(1.5f, Vector3.distance(pa, pb), 0.02f);
        assertEquals(0.5f, pa.y, 0.05f);
        assertEquals(0.5f, pb.y, 0.05f);
    }

    @Test
    void hingeOnlyAllowsRotationAroundItsAxis() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle door = dynamicBox(simulation, new Vector3(1, 0, 0));
        simulation.solver.add(anchor, door, new Hinge(new Vector3(), new Vector3(0, 1, 0), new Vector3(-1, 0, 0), new Vector3(0, 1, 0), STIFF));
        body(simulation, door).getVelocity().angular.set(2, 3, 1);
        step(simulation, 120);
        BodyReference b = body(simulation, door);
        Vector3 w = b.getVelocity().angular;
        assertTrue(Math.abs(w.x) < 0.05f && Math.abs(w.z) < 0.05f, "off-axis rotation should be removed: " + w);
        // Angular momentum about the hinge axis is conserved: I_cm * 3 = (I_cm + m d^2) * w -> w = 0.5 / (1/6 + 1).
        assertEquals(0.5f / (1 / 6f + 1), Math.abs(w.y), 0.01f, "rotation around the hinge axis remains: " + w);
        assertEquals(0, worldPoint(simulation, door, new Vector3(-1, 0, 0)).length(), 0.02f);
        assertEquals(1, axis(simulation, door, new Vector3(0, 1, 0)).y, 1e-3f);
    }

    @Test
    void angularHingeAlignsAxes() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        // Start misaligned by 0.4 radians.
        BodyHandle wheel = dynamicBox(simulation, new Vector3(3, 0, 0), Quaternion.createFromAxisAngle(new Vector3(1, 0, 0), 0.4f));
        simulation.solver.add(anchor, wheel, new AngularHinge(new Vector3(0, 0, 1), new Vector3(0, 0, 1), STIFF));
        step(simulation, 180);
        assertEquals(1, axis(simulation, wheel, new Vector3(0, 0, 1)).z, 1e-3f);
    }

    @Test
    void swivelHingeKeepsAxesPerpendicular() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle wheel = dynamicBox(simulation, new Vector3(0, -1, 0), Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 0.3f));
        simulation.solver.add(anchor, wheel, new SwivelHinge(new Vector3(), new Vector3(0, 1, 0), new Vector3(0, 1, 0), new Vector3(1, 0, 0), STIFF));
        body(simulation, wheel).getVelocity().angular.set(1, 1, 1);
        step(simulation, 180);
        assertEquals(0, axis(simulation, anchor, new Vector3(0, 1, 0)).dot(axis(simulation, wheel, new Vector3(1, 0, 0))), 0.01f);
        assertEquals(0, worldPoint(simulation, wheel, new Vector3(0, 1, 0)).length(), 0.02f);

        Simulation angularOnly = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a = kinematicAnchor(angularOnly, new Vector3());
        BodyHandle b = dynamicBox(angularOnly, new Vector3(2, 0, 0), Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), 0.3f));
        angularOnly.solver.add(a, b, new AngularSwivelHinge(new Vector3(0, 1, 0), new Vector3(1, 0, 0), STIFF));
        step(angularOnly, 180);
        assertEquals(0, axis(angularOnly, a, new Vector3(0, 1, 0)).dot(axis(angularOnly, b, new Vector3(1, 0, 0))), 0.01f);
    }

    @Test
    void distanceServoConvergesToTargetDistance() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a = dynamicBox(simulation, new Vector3(0, 0, 0));
        BodyHandle b = dynamicBox(simulation, new Vector3(4, 0, 0));
        simulation.solver.add(a, b, new DistanceServo(new Vector3(0.5f, 0, 0), new Vector3(-0.5f, 0, 0), 1, STIFF));
        step(simulation, 240);
        Vector3 anchorA = worldPoint(simulation, a, new Vector3(0.5f, 0, 0));
        Vector3 anchorB = worldPoint(simulation, b, new Vector3(-0.5f, 0, 0));
        assertEquals(1, Vector3.distance(anchorA, anchorB), 0.01f);
        // Momentum is conserved: the midpoint does not move.
        Vector3 mid = new Vector3().add(body(simulation, a).getPose().position).add(body(simulation, b).getPose().position).scale(0.5f);
        assertEquals(0, Vector3.distance(mid, new Vector3(2, 0, 0)), 0.01f);
    }

    @Test
    void distanceServoRespectsMaximumSpeed() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(10, 0, 0));
        simulation.solver.add(anchor, b, new DistanceServo(new Vector3(), new Vector3(), 1, STIFF, new ServoSettings(1, 0, Float.MAX_VALUE)));
        step(simulation, 30);
        assertEquals(1, body(simulation, b).getVelocity().linear.length(), 0.05f);
    }

    @Test
    void distanceLimitOnlyActsOutsideItsRange() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(2, 0, 0));
        simulation.solver.add(anchor, b, new DistanceLimit(new Vector3(), new Vector3(), 1, 3, STIFF));
        body(simulation, b).getVelocity().linear.set(1, 0, 0);
        step(simulation, 30);
        // Inside the range: free motion.
        assertEquals(2.5f, body(simulation, b).getPose().position.x, 0.02f);
        step(simulation, 120);
        assertEquals(3, body(simulation, b).getPose().position.x, 0.05f);
        body(simulation, b).getVelocity().linear.set(-5, 0, 0);
        float closest = Float.MAX_VALUE;
        for (int i = 0; i < 120; ++i) {
            step(simulation, 1);
            closest = Math.min(closest, body(simulation, b).getPose().position.x);
        }
        // The soft limit stops it near the minimum; the penetration recovery leaves a small rebound inside the range.
        assertEquals(1, closest, 0.1f);
        float x = body(simulation, b).getPose().position.x;
        assertTrue(x >= 0.95f && x < 1.5f, "body should stay near the minimum distance: " + x);
    }

    @Test
    void centerDistanceConstraintAndLimit() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a = dynamicBox(simulation, new Vector3(0, 0, 0));
        BodyHandle b = dynamicBox(simulation, new Vector3(0, 3, 0));
        simulation.solver.add(a, b, new CenterDistanceConstraint(2, STIFF));
        step(simulation, 240);
        assertEquals(2, Vector3.distance(body(simulation, a).getPose().position, body(simulation, b).getPose().position), 0.01f);

        Simulation limited = TestCallbacks.create(8, 1);
        BodyHandle anchor = kinematicAnchor(limited, new Vector3(0, 10, 0));
        BodyHandle hanging = dynamicBox(limited, new Vector3(0, 9, 0));
        limited.solver.add(anchor, hanging, new CenterDistanceLimit(0.5f, 4, STIFF));
        step(limited, 240);
        assertEquals(6, body(limited, hanging).getPose().position.y, 0.05f);
    }

    @Test
    void oneBodyLinearServoPullsPointToTarget() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle b = dynamicBox(simulation, new Vector3());
        Vector3 target = new Vector3(3, 4, 5);
        simulation.solver.add(b, new OneBodyLinearServo(new Vector3(0.5f, 0, 0), target, STIFF, ServoSettings.createDefault()));
        step(simulation, 300);
        // Gravity is resisted by the servo (a stiff spring sags slightly).
        assertEquals(0, Vector3.distance(worldPoint(simulation, b, new Vector3(0.5f, 0, 0)), target), 0.05f);
    }

    @Test
    void oneBodyAngularServoRotatesToTarget() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle b = dynamicBox(simulation, new Vector3());
        Quaternion target = Quaternion.createFromAxisAngle(new Vector3(1, 1, 0).normalize(), 2f);
        simulation.solver.add(b, new OneBodyAngularServo(target, STIFF, ServoSettings.createDefault()));
        step(simulation, 240);
        assertEquals(1, Math.abs(Quaternion.dot(body(simulation, b).getPose().orientation, target)), 1e-4f);
    }

    @Test
    void motorsReachTargetVelocities() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle spinner = dynamicBox(simulation, new Vector3());
        BodyHandle mover = dynamicBox(simulation, new Vector3(5, 0, 0));
        simulation.solver.add(spinner, new OneBodyAngularMotor(new Vector3(0, 2, 0), new MotorSettings(1000, 1e-4f)));
        simulation.solver.add(mover, new OneBodyLinearMotor(new Vector3(), new Vector3(0, 0, 3), new MotorSettings(1000, 1e-4f)));
        step(simulation, 30);
        assertEquals(2, body(simulation, spinner).getVelocity().angular.y, 0.01f);
        assertEquals(3, body(simulation, mover).getVelocity().linear.z, 0.01f);
    }

    @Test
    void motorForceIsLimited() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle mover = dynamicBox(simulation, new Vector3());
        // Mass 1, maximum force 1: acceleration of at most 1 unit/s^2.
        simulation.solver.add(mover, new OneBodyLinearMotor(new Vector3(), new Vector3(100, 0, 0), new MotorSettings(1, 1e-4f)));
        step(simulation, 60);
        assertEquals(1, body(simulation, mover).getVelocity().linear.x, 0.02f);
    }

    @Test
    void angularMotorAndServoActOnRelativeMotion() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(3, 0, 0));
        // AngularMotor drives wA - wB, so B spins at -target relative to a static A.
        simulation.solver.add(anchor, b, new AngularMotor(new Vector3(0, 0, 1.5f), new MotorSettings(1000, 1e-4f)));
        step(simulation, 30);
        assertEquals(-1.5f, body(simulation, b).getVelocity().angular.z, 0.01f);

        Simulation servo = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a2 = kinematicAnchor(servo, new Vector3());
        BodyHandle b2 = dynamicBox(servo, new Vector3(3, 0, 0));
        Quaternion target = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), 1.2f);
        servo.solver.add(a2, b2, new AngularServo(target, STIFF, ServoSettings.createDefault()));
        step(servo, 240);
        assertEquals(1, Math.abs(Quaternion.dot(body(servo, b2).getPose().orientation, target)), 1e-4f);
    }

    @Test
    void ballSocketServoAndMotor() {
        Simulation simulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(5, 0, 0));
        simulation.solver.add(anchor, b, new BallSocketServo(new Vector3(), new Vector3(), STIFF, new ServoSettings(2, 0, Float.MAX_VALUE)));
        step(simulation, 30);
        assertEquals(2, body(simulation, b).getVelocity().linear.length(), 0.05f, "servo speed is limited");
        step(simulation, 300);
        assertEquals(0, body(simulation, b).getPose().position.length(), 0.02f);

        Simulation motorSimulation = TestCallbacks.create(8, 1, NO_GRAVITY);
        BodyHandle a2 = kinematicAnchor(motorSimulation, new Vector3());
        BodyHandle b2 = dynamicBox(motorSimulation, new Vector3(5, 0, 0));
        // The motor drives the velocity of B's anchor relative to A toward the target (expressed in A's space).
        motorSimulation.solver.add(a2, b2, new BallSocketMotor(new Vector3(), new Vector3(0, 1, 0), new MotorSettings(1000, 1e-4f)));
        step(motorSimulation, 30);
        assertEquals(1, body(motorSimulation, b2).getVelocity().linear.y, 0.02f);
    }

    @Test
    void descriptionsRoundTripThroughTheSolver() {
        Simulation simulation = TestCallbacks.create(8, 1);
        BodyHandle a = dynamicBox(simulation, new Vector3());
        BodyHandle b = dynamicBox(simulation, new Vector3(1, 0, 0));
        Hinge hinge = new Hinge(new Vector3(1, 2, 3), new Vector3(0, 1, 0), new Vector3(4, 5, 6), new Vector3(1, 0, 0), new SpringSettings(12, 0.5f));
        ConstraintHandle handle = simulation.solver.add(a, b, hinge);
        Hinge read = simulation.solver.getDescription(handle, new Hinge());
        assertEquals(new Vector3(1, 2, 3), read.localOffsetA);
        assertEquals(new Vector3(1, 0, 0), read.localHingeAxisB);
        assertEquals(12, read.springSettings.getFrequency(), 1e-4f);
        DistanceServo servo = new DistanceServo(new Vector3(1, 0, 0), new Vector3(0, 1, 0), 2.5f, STIFF, new ServoSettings(3, 0.5f, 7));
        ConstraintHandle servoHandle = simulation.solver.add(a, b, servo);
        DistanceServo readServo = simulation.solver.getDescription(servoHandle, new DistanceServo());
        assertEquals(2.5f, readServo.targetDistance);
        assertEquals(3, readServo.servoSettings.maximumSpeed);
        assertEquals(0.5f, readServo.servoSettings.baseSpeed);
        assertEquals(7, readServo.servoSettings.maximumForce);
        // Applying a modified description updates the constraint in place.
        readServo.targetDistance = 4;
        simulation.solver.applyDescription(servoHandle, readServo);
        assertEquals(4, simulation.solver.getDescription(servoHandle, new DistanceServo()).targetDistance);
    }

    @Test
    void jointedIslandSleepsAndWakesWithConstraintsIntact() {
        Simulation simulation = TestCallbacks.create(8, 1);
        TypedIndex ground = simulation.shapes.add(new Box(100, 1, 100));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), ground));
        TypedIndex boxShape = simulation.shapes.add(new Box(1, 1, 1));
        BodyHandle a = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(0, 0.5f, 0)), new Box(1, 1, 1).computeInertia(1),
                new CollidableDescription(boxShape, 0.1f), new BodyActivityDescription(0.01f)));
        BodyHandle b = simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(new Vector3(2, 0.5f, 0)), new Box(1, 1, 1).computeInertia(1),
                new CollidableDescription(boxShape, 0.1f), new BodyActivityDescription(0.01f)));
        ConstraintHandle joint = simulation.solver.add(a, b, new BallSocket(new Vector3(1, 0, 0), new Vector3(-1, 0, 0), STIFF));
        for (int i = 0; i < 900 && simulation.bodies.isAwake(a); ++i)
            step(simulation, 1);
        assertFalse(simulation.bodies.isAwake(a));
        assertFalse(simulation.bodies.isAwake(b), "jointed bodies sleep together");
        assertTrue(simulation.solver.constraintExists(joint));
        // Description of a sleeping constraint can be read without waking it.
        BallSocket read = simulation.solver.getDescription(joint, new BallSocket());
        assertEquals(new Vector3(1, 0, 0), read.localOffsetA);
        assertFalse(simulation.bodies.isAwake(a));
        // Pull one body: wake the island and check the joint drags the other along.
        body(simulation, a).setAwake(true);
        assertTrue(simulation.bodies.isAwake(b));
        body(simulation, a).getVelocity().linear.set(0, 0, 3);
        step(simulation, 60);
        // Ground friction stops the pair quickly, but the joint must have dragged B.
        assertTrue(body(simulation, b).getPose().position.z > 0.05f, "joint should drag B along: " + body(simulation, b).getPose().position);
        assertEquals(0, Vector3.distance(worldPoint(simulation, a, new Vector3(1, 0, 0)), worldPoint(simulation, b, new Vector3(-1, 0, 0))), 0.05f);
    }

    @Test
    void sphereOnHingedPaddleStaysFinite() {
        // Stress: joints and contacts together with a motorized kinematic-free setup.
        Simulation simulation = TestCallbacks.create(8, 2);
        TypedIndex ground = simulation.shapes.add(new Box(100, 1, 100));
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), ground));
        BodyHandle anchor = kinematicAnchor(simulation, new Vector3(0, 3, 0));
        BodyHandle paddle = simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(0, 3, 0)), 2, simulation.shapes, new Box(4, 0.2f, 1)));
        simulation.solver.add(anchor, paddle, new Hinge(new Vector3(), new Vector3(0, 0, 1), new Vector3(), new Vector3(0, 0, 1), STIFF));
        simulation.solver.add(anchor, paddle, new AngularMotor(new Vector3(0, 0, 2), new MotorSettings(100, 1e-3f)));
        for (int i = 0; i < 20; ++i)
            simulation.bodies.add(BodyDescription.createConvexDynamic(new RigidPose(new Vector3(-1 + (i % 5) * 0.5f, 5 + i * 0.6f, 0)), 0.2f, simulation.shapes, new Sphere(0.2f)));
        step(simulation, 600);
        assertFinite(simulation, paddle);
        assertEquals(0, body(simulation, paddle).getPose().position.length() - 3, 0.05f);
    }
}
