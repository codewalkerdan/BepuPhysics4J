package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.demos.SubgroupFilteredCallbacks;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.constraints.AngularMotor;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.Hinge;
import com.codewalker.bepu.physics.constraints.MotorSettings;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.SwingLimit;
import com.codewalker.bepu.physics.constraints.SwivelHinge;
import com.codewalker.bepu.physics.constraints.TwistLimit;
import com.codewalker.bepu.physics.constraints.TwistServo;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * A grid of ragdolls dropped onto each other. Every ragdoll is its own collision group, and the connected pieces of a
 * ragdoll don't collide with each other ({@link SubgroupCollisionFilter}), so the joints can overlap freely while
 * different ragdolls and unconnected limbs still collide. Port of bepu's RagdollDemo (smaller grid).
 */
public final class RagdollScene extends DemoScene {
    private static final float PI = (float) Math.PI;
    private static final int WIDTH = 4, HEIGHT = 4, LENGTH = 4;

    private final CollidableProperty<SubgroupCollisionFilter> filters = new CollidableProperty<>();

    @Override
    public String name() {
        return "Ragdolls (collision filtering)";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-6, 5, -8);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 2.5f, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new SubgroupFilteredCallbacks(filters), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        int ragdollIndex = 0;
        Vector3 spacing = new Vector3(2, 3, 1);
        Vector3 origin = new Vector3(-0.5f * spacing.x * WIDTH, 0.2f, -0.5f * spacing.z * LENGTH);
        Quaternion orientation = Quaternion.createFromAxisAngle(new Vector3(0, 1, 0), PI * 0.05f);
        for (int i = 0; i < WIDTH; ++i)
            for (int j = 0; j < HEIGHT; ++j)
                for (int k = 0; k < LENGTH; ++k)
                    addRagdoll(new Vector3(origin.x + spacing.x * i, origin.y + spacing.y * j, origin.z + spacing.z * k), orientation, ragdollIndex++, filters, simulation);
        simulation.statics.add(new StaticDescription(new Vector3(0, -0.5f, 0), simulation.shapes.add(new Box(300, 1, 300))));
    }

    /** Handles of the bodies of one ragdoll, in creation order: hips, abdomen, chest, head, then each limb. */
    public record RagdollHandles(BodyHandle hips, BodyHandle abdomen, BodyHandle chest, BodyHandle head, Limb rightArm, Limb leftArm, Limb rightLeg, Limb leftLeg) {
    }

    /** Upper, lower and end (hand or foot) pieces of a limb. */
    public record Limb(BodyHandle upper, BodyHandle lower, BodyHandle end) {
    }

    /**
     * Adds a ragdoll standing at {@code position}, with its 16 pieces in collision group {@code ragdollIndex} and
     * collisions disabled between connected pieces.
     */
    public static RagdollHandles addRagdoll(Vector3 position, Quaternion orientation, int ragdollIndex, CollidableProperty<SubgroupCollisionFilter> filters, Simulation simulation) {
        RigidPose ragdollPose = new RigidPose(position, orientation);
        Quaternion horizontal = Quaternion.createFromAxisAngle(new Vector3(0, 0, 1), PI / 2);
        RigidPose hipsPose = new RigidPose(new Vector3(0, 1.1f, 0), horizontal);
        BodyHandle hips = addBody(new Capsule(0.17f, 0.25f), 8, worldPose(hipsPose.position, hipsPose.orientation, ragdollPose), simulation);
        RigidPose abdomenPose = new RigidPose(new Vector3(0, 1.3f, 0), horizontal);
        BodyHandle abdomen = addBody(new Capsule(0.17f, 0.22f), 7, worldPose(abdomenPose.position, abdomenPose.orientation, ragdollPose), simulation);
        RigidPose chestPose = new RigidPose(new Vector3(0, 1.6f, 0), horizontal);
        BodyHandle chest = addBody(new Capsule(0.21f, 0.3f), 10, worldPose(chestPose.position, chestPose.orientation, ragdollPose), simulation);
        RigidPose headPose = new RigidPose(new Vector3(0, 2.05f, 0), Quaternion.identity());
        BodyHandle head = addBody(new Sphere(0.2f), 5, worldPose(headPose.position, headPose.orientation, ragdollPose), simulation);

        SpringSettings spring = new SpringSettings(15, 1);
        // Hips-Abdomen and Abdomen-Chest: identical spine joints.
        spine(simulation, hips, hipsPose, abdomen, abdomenPose, spring);
        spine(simulation, abdomen, abdomenPose, chest, chestPose, spring);

        // Chest-Head
        Vector3 neck = mid(headPose.position, chestPose.position);
        simulation.solver.add(chest, head, new BallSocket(local(sub(neck, chestPose.position), chestPose.orientation), sub(neck, headPose.position), spring));
        simulation.solver.add(chest, head, new SwingLimit(local(new Vector3(0, 1, 0), chestPose.orientation), new Vector3(0, 1, 0), PI / 2 * 0.9f, spring));
        simulation.solver.add(chest, head, new TwistLimit(
                localBasis(createBasis(new Vector3(0, 1, 0), new Vector3(1, 0, 0)), chestPose.orientation),
                localBasis(createBasis(new Vector3(0, 1, 0), new Vector3(1, 0, 0)), headPose.orientation), PI * -0.5f, PI * 0.5f, spring));
        simulation.solver.add(chest, head, angularMotor());

        SubgroupCollisionFilter hipsFilter = filters.set(hips, new SubgroupCollisionFilter(ragdollIndex, 0));
        SubgroupCollisionFilter abdomenFilter = filters.set(abdomen, new SubgroupCollisionFilter(ragdollIndex, 1));
        SubgroupCollisionFilter chestFilter = filters.set(chest, new SubgroupCollisionFilter(ragdollIndex, 2));
        SubgroupCollisionFilter headFilter = filters.set(head, new SubgroupCollisionFilter(ragdollIndex, 3));
        // Disable collisions in the torso and head.
        SubgroupCollisionFilter.disableCollision(hipsFilter, abdomenFilter);
        SubgroupCollisionFilter.disableCollision(abdomenFilter, chestFilter);
        SubgroupCollisionFilter.disableCollision(chestFilter, headFilter);

        // The limbs disable their collisions with the chest and hips filters, which are mutated in place.
        Limb rightArm = addArm(1, add(chestPose.position, new Vector3(0.4f, 0.1f, 0)), chestPose, chest, chestFilter, 4, ragdollIndex, ragdollPose, filters, spring, simulation);
        Limb leftArm = addArm(-1, add(chestPose.position, new Vector3(-0.4f, 0.1f, 0)), chestPose, chest, chestFilter, 7, ragdollIndex, ragdollPose, filters, spring, simulation);
        Limb rightLeg = addLeg(add(hipsPose.position, new Vector3(-0.17f, -0.2f, 0)), hipsPose, hips, hipsFilter, 10, ragdollIndex, ragdollPose, filters, spring, simulation);
        Limb leftLeg = addLeg(add(hipsPose.position, new Vector3(0.17f, -0.2f, 0)), hipsPose, hips, hipsFilter, 13, ragdollIndex, ragdollPose, filters, spring, simulation);
        return new RagdollHandles(hips, abdomen, chest, head, rightArm, leftArm, rightLeg, leftLeg);
    }

    private static void spine(Simulation simulation, BodyHandle a, RigidPose poseA, BodyHandle b, RigidPose poseB, SpringSettings spring) {
        Vector3 joint = mid(poseA.position, poseB.position);
        simulation.solver.add(a, b, new BallSocket(local(sub(joint, poseA.position), poseA.orientation), local(sub(joint, poseB.position), poseB.orientation), spring));
        simulation.solver.add(a, b, new SwingLimit(local(new Vector3(0, 1, 0), poseA.orientation), local(new Vector3(0, 1, 0), poseB.orientation), PI * 0.27f, spring));
        simulation.solver.add(a, b, new TwistLimit(
                localBasis(createBasis(new Vector3(0, 1, 0), new Vector3(1, 0, 0)), poseA.orientation),
                localBasis(createBasis(new Vector3(0, 1, 0), new Vector3(1, 0, 0)), poseB.orientation), PI * -0.2f, PI * 0.2f, spring));
        simulation.solver.add(a, b, angularMotor());
    }

    private static Limb addArm(float sign, Vector3 localShoulder, RigidPose localChestPose, BodyHandle chest, SubgroupCollisionFilter chestFilter, int limbBaseBitIndex,
                               int ragdollIndex, RigidPose ragdollPose, CollidableProperty<SubgroupCollisionFilter> filters, SpringSettings spring, Simulation simulation) {
        Vector3 localElbow = add(localShoulder, new Vector3(sign * 0.45f, 0, 0));
        Vector3 localWrist = add(localElbow, new Vector3(sign * 0.45f, 0, 0));
        Vector3 handPosition = add(localWrist, new Vector3(sign * 0.1f, 0, 0));
        Segment upperArm = segment(localShoulder, localElbow, 0.1f);
        BodyHandle upper = addBody(upperArm.capsule, 5, worldPose(upperArm.position, upperArm.orientation, ragdollPose), simulation);
        Segment lowerArm = segment(localElbow, localWrist, 0.09f);
        BodyHandle lower = addBody(lowerArm.capsule, 5, worldPose(lowerArm.position, lowerArm.orientation, ragdollPose), simulation);
        BodyHandle hand = addBody(new Box(0.2f, 0.1f, 0.2f), 2, worldPose(handPosition, Quaternion.identity(), ragdollPose), simulation);

        // Chest-Upper Arm
        simulation.solver.add(chest, upper, new BallSocket(local(sub(localShoulder, localChestPose.position), localChestPose.orientation),
                local(sub(localShoulder, upperArm.position), upperArm.orientation), spring));
        simulation.solver.add(chest, upper, new SwingLimit(local(new Vector3(sign, 0, 1).normalize(), localChestPose.orientation),
                local(new Vector3(sign, 0, 0), upperArm.orientation), PI * 0.56f, spring));
        simulation.solver.add(chest, upper, new TwistLimit(
                localBasis(createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, -1)), localChestPose.orientation),
                localBasis(createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, -1)), upperArm.orientation), PI * -0.55f, PI * 0.55f, spring));
        simulation.solver.add(chest, upper, angularMotor());

        // Upper Arm-Lower Arm
        simulation.solver.add(upper, lower, new SwivelHinge(local(sub(localElbow, upperArm.position), upperArm.orientation), new Vector3(1, 0, 0),
                local(sub(localElbow, lowerArm.position), lowerArm.orientation), new Vector3(0, 1, 0), spring));
        simulation.solver.add(upper, lower, new SwingLimit(new Vector3(0, 1, 0), new Vector3(sign, 0, 0), PI / 2, spring));
        simulation.solver.add(upper, lower, new TwistLimit(
                localBasis(createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, -1)), upperArm.orientation),
                localBasis(createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, -1)), lowerArm.orientation), PI * -0.55f, PI * 0.55f, spring));
        simulation.solver.add(upper, lower, angularMotor());

        // Lower Arm-Hand
        simulation.solver.add(lower, hand, new BallSocket(local(sub(localWrist, lowerArm.position), lowerArm.orientation), sub(localWrist, handPosition), spring));
        simulation.solver.add(lower, hand, new SwingLimit(local(new Vector3(sign, 0, 0), lowerArm.orientation), new Vector3(sign, 0, 0), PI / 2, spring));
        simulation.solver.add(lower, hand, new TwistServo(
                localBasis(createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, 1)), lowerArm.orientation),
                createBasis(new Vector3(1, 0, 0), new Vector3(0, 0, 1)), 0, spring, new ServoSettings(Float.MAX_VALUE, 0, Float.MAX_VALUE)));
        simulation.solver.add(lower, hand, angularMotor());

        return filterLimb(upper, lower, hand, chestFilter, limbBaseBitIndex, ragdollIndex, filters);
    }

    private static Limb addLeg(Vector3 localHip, RigidPose localHipsPose, BodyHandle hips, SubgroupCollisionFilter hipsFilter, int limbBaseBitIndex,
                               int ragdollIndex, RigidPose ragdollPose, CollidableProperty<SubgroupCollisionFilter> filters, SpringSettings spring, Simulation simulation) {
        Vector3 localKnee = sub(localHip, new Vector3(0, 0.5f, 0));
        Vector3 localAnkle = sub(localKnee, new Vector3(0, 0.5f, 0));
        Vector3 localFoot = add(localAnkle, new Vector3(0, -0.075f, 0.05f));
        Segment upperLeg = segment(localHip, localKnee, 0.12f);
        BodyHandle upper = addBody(upperLeg.capsule, 5, worldPose(upperLeg.position, upperLeg.orientation, ragdollPose), simulation);
        Segment lowerLeg = segment(localKnee, localAnkle, 0.11f);
        BodyHandle lower = addBody(lowerLeg.capsule, 5, worldPose(lowerLeg.position, lowerLeg.orientation, ragdollPose), simulation);
        BodyHandle foot = addBody(new Box(0.2f, 0.15f, 0.3f), 2, worldPose(localFoot, Quaternion.identity(), ragdollPose), simulation);

        // Hips-Upper Leg
        boolean left = localHip.x < 0;
        simulation.solver.add(hips, upper, new BallSocket(local(sub(localHip, localHipsPose.position), localHipsPose.orientation),
                local(sub(localHip, upperLeg.position), upperLeg.orientation), spring));
        simulation.solver.add(hips, upper, new SwingLimit(local(new Vector3(Math.signum(localHip.x), -1, 0).normalize(), localHipsPose.orientation),
                local(new Vector3(0, -1, 0), upperLeg.orientation), PI / 2, spring));
        simulation.solver.add(hips, upper, new TwistLimit(
                localBasis(createBasis(new Vector3(0, -1, 0), new Vector3(0, 0, 1)), localHipsPose.orientation),
                localBasis(createBasis(new Vector3(0, -1, 0), new Vector3(0, 0, 1)), upperLeg.orientation),
                left ? PI * -0.05f : PI * -0.55f, left ? PI * 0.55f : PI * 0.05f, spring));
        simulation.solver.add(hips, upper, angularMotor());

        // Upper Leg-Lower Leg
        simulation.solver.add(upper, lower, new Hinge(local(sub(localKnee, upperLeg.position), upperLeg.orientation), local(new Vector3(1, 0, 0), upperLeg.orientation),
                local(sub(localKnee, lowerLeg.position), lowerLeg.orientation), local(new Vector3(1, 0, 0), lowerLeg.orientation), spring));
        simulation.solver.add(upper, lower, new SwingLimit(local(new Vector3(0, 0, 1), upperLeg.orientation), local(new Vector3(0, 1, 0), lowerLeg.orientation), PI / 2, spring));
        simulation.solver.add(upper, lower, angularMotor());

        // Lower Leg-Foot
        simulation.solver.add(lower, foot, new BallSocket(local(sub(localAnkle, lowerLeg.position), lowerLeg.orientation), sub(localAnkle, localFoot), spring));
        simulation.solver.add(lower, foot, new SwingLimit(local(new Vector3(0, 1, 0), lowerLeg.orientation), new Vector3(0, 1, 0), 1, spring));
        simulation.solver.add(lower, foot, new TwistServo(
                localBasis(createBasis(new Vector3(0, 1, 0), new Vector3(0, 0, 1)), lowerLeg.orientation),
                createBasis(new Vector3(0, 1, 0), new Vector3(0, 0, 1)), 0, spring, new ServoSettings(Float.MAX_VALUE, 0, Float.MAX_VALUE)));
        simulation.solver.add(lower, foot, angularMotor());

        return filterLimb(upper, lower, foot, hipsFilter, limbBaseBitIndex, ragdollIndex, filters);
    }

    /** Gives a limb's three pieces consecutive subgroups and disables collisions along the chain from the torso. */
    private static Limb filterLimb(BodyHandle upper, BodyHandle lower, BodyHandle end, SubgroupCollisionFilter torsoFilter, int limbBaseBitIndex,
                                   int ragdollIndex, CollidableProperty<SubgroupCollisionFilter> filters) {
        SubgroupCollisionFilter upperFilter = filters.set(upper, new SubgroupCollisionFilter(ragdollIndex, limbBaseBitIndex));
        SubgroupCollisionFilter lowerFilter = filters.set(lower, new SubgroupCollisionFilter(ragdollIndex, limbBaseBitIndex + 1));
        SubgroupCollisionFilter endFilter = filters.set(end, new SubgroupCollisionFilter(ragdollIndex, limbBaseBitIndex + 2));
        SubgroupCollisionFilter.disableCollision(torsoFilter, upperFilter);
        SubgroupCollisionFilter.disableCollision(upperFilter, lowerFilter);
        SubgroupCollisionFilter.disableCollision(lowerFilter, endFilter);
        return new Limb(upper, lower, end);
    }

    private static BodyHandle addBody(IConvexShape shape, float mass, RigidPose pose, Simulation simulation) {
        return simulation.bodies.add(BodyDescription.createDynamic(pose, shape.computeInertia(mass), new CollidableDescription(simulation.shapes.add(shape)), new BodyActivityDescription(0.01f)));
    }

    /**
     * Damps relative rotation between connected pieces. With zero softness and a finite force (about 75) the ragdolls
     * act more like action figures instead.
     */
    private static AngularMotor angularMotor() {
        return new AngularMotor(new Vector3(), new MotorSettings(Float.MAX_VALUE, 0.01f));
    }

    private record Segment(Capsule capsule, Vector3 position, Quaternion orientation) {
    }

    /** A capsule spanning start to end; the capsule's length runs along its local y axis. */
    private static Segment segment(Vector3 start, Vector3 end, float radius) {
        Vector3 offset = sub(end, start);
        float length = offset.length();
        Vector3 cross = new Vector3().cross(new Vector3(offset).scale(1 / length), new Vector3(0, 1, 0));
        float crossLength = cross.length();
        Quaternion orientation = crossLength > 1e-8f
                ? Quaternion.createFromAxisAngle(cross.scale(1 / crossLength), (float) Math.asin(crossLength))
                : Quaternion.identity();
        return new Segment(new Capsule(radius, length), mid(start, end), orientation);
    }

    /** An orientation whose local z axis is {@code z} and whose x axis is as close to {@code x} as possible. */
    private static Quaternion createBasis(Vector3 z, Vector3 x) {
        Matrix3x3 basis = new Matrix3x3();
        basis.z.normalize(z);
        basis.y.cross(basis.z, x).normalize();
        basis.x.cross(basis.y, basis.z);
        return Quaternion.createFromRotationMatrix(basis, new Quaternion());
    }

    private static RigidPose worldPose(Vector3 localPosition, Quaternion localOrientation, RigidPose ragdollPose) {
        Vector3 position = Quaternion.transform(localPosition, ragdollPose.orientation).add(ragdollPose.position);
        return new RigidPose(position, Quaternion.concatenate(localOrientation, ragdollPose.orientation));
    }

    /** Expresses a ragdoll-space vector in the local space of a piece with the given ragdoll-space orientation. */
    private static Vector3 local(Vector3 v, Quaternion orientation) {
        return Quaternion.transformByConjugate(v, orientation, new Vector3());
    }

    /** basis followed by the inverse of the piece's orientation, like bepu's Concatenate(basis, Conjugate(orientation)). */
    private static Quaternion localBasis(Quaternion basis, Quaternion orientation) {
        return Quaternion.concatenate(basis, Quaternion.conjugate(orientation, new Quaternion()));
    }

    private static Vector3 add(Vector3 a, Vector3 b) {
        return new Vector3().add(a, b);
    }

    private static Vector3 sub(Vector3 a, Vector3 b) {
        return new Vector3().sub(a, b);
    }

    private static Vector3 mid(Vector3 a, Vector3 b) {
        return add(a, b).scale(0.5f);
    }
}
