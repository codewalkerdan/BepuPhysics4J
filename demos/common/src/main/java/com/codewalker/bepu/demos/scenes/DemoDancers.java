package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.SubgroupCollisionFilter;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyInertia;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.CollidableProperty;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.INarrowPhaseCallbacks;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.physics.constraints.AngularHinge;
import com.codewalker.bepu.physics.constraints.AngularServo;
import com.codewalker.bepu.physics.constraints.BallSocket;
import com.codewalker.bepu.physics.constraints.OneBodyAngularServo;
import com.codewalker.bepu.physics.constraints.OneBodyLinearServo;
import com.codewalker.bepu.physics.constraints.ServoSettings;
import com.codewalker.bepu.physics.constraints.SpringSettings;
import com.codewalker.bepu.physics.constraints.SwingLimit;
import com.codewalker.bepu.physics.constraints.TwistServo;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * A servo-driven main dancer in the main simulation, plus a grid of background dancers, each in its own single threaded
 * simulation (cosmetic physics that doesn't interact with the main simulation), replaying the main dancer's recorded
 * motion with a delay as kinematic bodies and wearing whatever {@link DressUpDancer} attaches. The dancer simulations run
 * in parallel. Port of bepu's DemoDancers, shared by the dancer scenes.
 */
final class DemoDancers {
    /** Body handles of a dancer, in the order the motion history stores them. */
    static final int BODY_COUNT = 12;
    static final int UPPER_LEFT_LEG = 0, LOWER_LEFT_LEG = 1, UPPER_RIGHT_LEG = 2, LOWER_RIGHT_LEG = 3, UPPER_LEFT_ARM = 4, LOWER_LEFT_ARM = 5,
            UPPER_RIGHT_ARM = 6, LOWER_RIGHT_ARM = 7, HIPS = 8, ABDOMEN = 9, CHEST = 10, HEAD = 11;

    /** Yanks one of the main dancer's limbs around with a servo. */
    static final class DancerControl {
        final ConstraintHandle servo;
        final OneBodyLinearServo description;

        DancerControl(Simulation simulation, BodyHandle body, Vector3 worldControlPoint, ServoSettings servoSettings, SpringSettings springSettings) {
            RigidPose pose = simulation.bodies.getBodyReference(body).getPose();
            Vector3 localOffset = Quaternion.transformByConjugate(new Vector3().sub(worldControlPoint, pose.position), pose.orientation, new Vector3());
            description = new OneBodyLinearServo(localOffset, worldControlPoint, springSettings, servoSettings);
            servo = simulation.solver.add(body, description);
        }

        void updateTarget(Simulation simulation, Vector3 target) {
            description.target.set(target);
            simulation.solver.applyDescription(servo, description);
        }
    }

    /** Creates a dancer simulation's narrow phase callbacks (bepu's IDancerNarrowPhaseCallbacks.Create). */
    @FunctionalInterface
    interface CallbacksFactory<TFilter> {
        INarrowPhaseCallbacks create(CollidableProperty<TFilter> filters, PairMaterialProperties material, int minimumDistanceForSelfCollisions);
    }

    /** Adds clothing to a background dancer. */
    @FunctionalInterface
    interface DressUpDancer<TFilter> {
        void dressUp(Simulation simulation, CollidableProperty<TFilter> filters, BodyHandle[] bodyHandles, int dancerIndex, int dancerGridWidth, float levelOfDetail);
    }

    static final float LEG_OFFSET_X = 0.135f;
    static final float ARM_OFFSET_X = 0.25f;
    static final int HISTORY_LENGTH = 256;

    final BodyHandle[] sourceBodyHandles = new BodyHandle[BODY_COUNT];
    Simulation[] simulations;
    BodyHandle[][] handles;
    int dancerGridWidth, dancerGridLength;
    private DancerControl hipsControl, leftFootControl, rightFootControl, leftHandControl, rightHandControl;
    /** Recorded poses and velocities of the main dancer's bodies, BODY_COUNT per frame, oldest first (a ring buffer). */
    private final RigidPose[] historyPoses = new RigidPose[HISTORY_LENGTH * BODY_COUNT];
    private final BodyVelocity[] historyVelocities = new BodyVelocity[HISTORY_LENGTH * BODY_COUNT];
    private int historyStart, historyCount;
    private double time;

    <TFilter> DemoDancers(int dancerGridWidth, int dancerGridLength, Simulation mainSimulation, CollidableProperty<SubgroupCollisionFilter> mainCollisionFilters,
                          SolveDescription dancerSolveDescription, CallbacksFactory<TFilter> callbacksFactory, DressUpDancer<TFilter> dressUpDancer,
                          TFilter filterForDancerBodies) {
        for (int i = 0; i < historyPoses.length; ++i) {
            historyPoses[i] = new RigidPose();
            historyVelocities[i] = new BodyVelocity();
        }
        this.dancerGridWidth = dancerGridWidth;
        this.dancerGridLength = dancerGridLength;
        Vector3 hipsPosition = new Vector3();
        Vector3 abdomenPosition = hipsPosition.copy().add(0, 0.25f, 0);
        Vector3 chestPosition = abdomenPosition.copy().add(0, 0.25f, 0);
        Vector3 headPosition = chestPosition.copy().add(0, 0.4f, 0);
        // Joint locations, for building limb capsules from their endpoints. No hands or feet; they don't matter for scooting a dress around.
        Vector3 kneePosition = hipsPosition.copy().add(0, -0.5f, 0);
        Vector3 anklePosition = kneePosition.copy().add(0, -0.5f, 0);
        Vector3 elbowPosition = chestPosition.copy().add(0, 0.39f, 0);
        Vector3 wristPosition = elbowPosition.copy().add(0, 0.39f, 0);
        Vector3 armOffset = new Vector3(ARM_OFFSET_X, 0, 0);
        Vector3 legOffset = new Vector3(LEG_OFFSET_X, 0, 0);
        int groupIndex = 0;

        RagdollScene.Segment hip = RagdollScene.segment(hipsPosition.copy().sub(legOffset), hipsPosition.copy().add(legOffset), 0.14f);
        sourceBodyHandles[HIPS] = addBody(mainSimulation, hip.capsule(), new RigidPose(hipsPosition, hip.orientation()));
        SubgroupCollisionFilter hipsFilter = mainCollisionFilters.set(sourceBodyHandles[HIPS], new SubgroupCollisionFilter(groupIndex, 0));
        Vector3 scaledLegOffset = legOffset.copy().scale(0.8f);
        RagdollScene.Segment abdomen = RagdollScene.segment(abdomenPosition.copy().sub(scaledLegOffset), abdomenPosition.copy().add(scaledLegOffset), 0.13f);
        sourceBodyHandles[ABDOMEN] = addBody(mainSimulation, abdomen.capsule(), new RigidPose(abdomenPosition, abdomen.orientation()));
        SubgroupCollisionFilter abdomenFilter = mainCollisionFilters.set(sourceBodyHandles[ABDOMEN], new SubgroupCollisionFilter(groupIndex, 1));
        RagdollScene.Segment chest = RagdollScene.segment(abdomenPosition.copy().sub(scaledLegOffset), abdomenPosition.copy().add(scaledLegOffset), 0.165f);
        sourceBodyHandles[CHEST] = addBody(mainSimulation, chest.capsule(), new RigidPose(chestPosition, chest.orientation()));
        SubgroupCollisionFilter chestFilter = mainCollisionFilters.set(sourceBodyHandles[CHEST], new SubgroupCollisionFilter(groupIndex, 2));
        Sphere headShape = new Sphere(0.17f);
        sourceBodyHandles[HEAD] = addBody(mainSimulation, headShape, new RigidPose(headPosition));
        SubgroupCollisionFilter headFilter = mainCollisionFilters.set(sourceBodyHandles[HEAD], new SubgroupCollisionFilter(groupIndex, 3));
        SpringSettings springSettings = new SpringSettings(30, 1);
        connect(mainSimulation, sourceBodyHandles[HIPS], sourceBodyHandles[ABDOMEN], mid(hipsPosition, abdomenPosition), springSettings, hipsFilter, abdomenFilter);
        constrainOrientation(mainSimulation, sourceBodyHandles[HIPS], sourceBodyHandles[ABDOMEN]);
        connect(mainSimulation, sourceBodyHandles[ABDOMEN], sourceBodyHandles[CHEST], mid(abdomenPosition, chestPosition), springSettings, abdomenFilter, chestFilter);
        constrainOrientation(mainSimulation, sourceBodyHandles[ABDOMEN], sourceBodyHandles[CHEST]);
        connect(mainSimulation, sourceBodyHandles[CHEST], sourceBodyHandles[HEAD], mid(chestPosition, headPosition), springSettings, chestFilter, headFilter);
        constrainOrientation(mainSimulation, sourceBodyHandles[CHEST], sourceBodyHandles[HEAD]);

        RagdollScene.Segment upperLeg = RagdollScene.segment(hipsPosition, kneePosition, 0.11f);
        RagdollScene.Segment lowerLeg = RagdollScene.segment(kneePosition, anklePosition, 0.1f);
        sourceBodyHandles[UPPER_LEFT_LEG] = addBody(mainSimulation, upperLeg.capsule(), new RigidPose(upperLeg.position().copy().sub(legOffset), upperLeg.orientation()));
        sourceBodyHandles[LOWER_LEFT_LEG] = addBody(mainSimulation, lowerLeg.capsule(), new RigidPose(lowerLeg.position().copy().sub(legOffset), lowerLeg.orientation()));
        sourceBodyHandles[UPPER_RIGHT_LEG] = addBody(mainSimulation, upperLeg.capsule(), new RigidPose(upperLeg.position().copy().add(legOffset), upperLeg.orientation()));
        sourceBodyHandles[LOWER_RIGHT_LEG] = addBody(mainSimulation, lowerLeg.capsule(), new RigidPose(lowerLeg.position().copy().add(legOffset), lowerLeg.orientation()));
        createLimb(mainSimulation, mainCollisionFilters, sourceBodyHandles[HIPS], sourceBodyHandles[UPPER_LEFT_LEG], sourceBodyHandles[LOWER_LEFT_LEG],
                hipsPosition.copy().sub(legOffset), kneePosition.copy().sub(legOffset), springSettings, groupIndex, 4);
        createLimb(mainSimulation, mainCollisionFilters, sourceBodyHandles[HIPS], sourceBodyHandles[UPPER_RIGHT_LEG], sourceBodyHandles[LOWER_RIGHT_LEG],
                hipsPosition.copy().add(legOffset), kneePosition.copy().add(legOffset), springSettings, groupIndex, 6);

        RagdollScene.Segment upperArm = RagdollScene.segment(chestPosition, elbowPosition, 0.08f);
        RagdollScene.Segment lowerArm = RagdollScene.segment(elbowPosition, wristPosition, 0.075f);
        sourceBodyHandles[UPPER_LEFT_ARM] = addBody(mainSimulation, upperArm.capsule(), new RigidPose(upperArm.position().copy().sub(armOffset), upperArm.orientation()));
        sourceBodyHandles[LOWER_LEFT_ARM] = addBody(mainSimulation, lowerArm.capsule(), new RigidPose(lowerArm.position().copy().sub(armOffset), lowerArm.orientation()));
        sourceBodyHandles[UPPER_RIGHT_ARM] = addBody(mainSimulation, upperArm.capsule(), new RigidPose(upperArm.position().copy().add(armOffset), upperArm.orientation()));
        sourceBodyHandles[LOWER_RIGHT_ARM] = addBody(mainSimulation, lowerArm.capsule(), new RigidPose(lowerArm.position().copy().add(armOffset), lowerArm.orientation()));
        createLimb(mainSimulation, mainCollisionFilters, sourceBodyHandles[CHEST], sourceBodyHandles[UPPER_LEFT_ARM], sourceBodyHandles[LOWER_LEFT_ARM],
                chestPosition.copy().sub(armOffset), elbowPosition.copy().sub(armOffset), springSettings, groupIndex, 8);
        createLimb(mainSimulation, mainCollisionFilters, sourceBodyHandles[CHEST], sourceBodyHandles[UPPER_RIGHT_ARM], sourceBodyHandles[LOWER_RIGHT_ARM],
                chestPosition.copy().add(armOffset), elbowPosition.copy().add(armOffset), springSettings, groupIndex, 10);

        hipsControl = new DancerControl(mainSimulation, sourceBodyHandles[HIPS], hipsPosition, ServoSettings.createDefault(), new SpringSettings(5, 1));
        mainSimulation.solver.add(sourceBodyHandles[HIPS], new OneBodyAngularServo(mainSimulation.bodies.getBodyReference(sourceBodyHandles[HIPS]).getPose().orientation,
                new SpringSettings(30, 1), ServoSettings.createDefault()));
        SpringSettings limbSpringSettings = new SpringSettings(4, 1);
        leftFootControl = new DancerControl(mainSimulation, sourceBodyHandles[LOWER_LEFT_LEG], anklePosition.copy().sub(legOffset), ServoSettings.createDefault(), limbSpringSettings);
        rightFootControl = new DancerControl(mainSimulation, sourceBodyHandles[LOWER_RIGHT_LEG], anklePosition.copy().add(legOffset), ServoSettings.createDefault(), limbSpringSettings);
        leftHandControl = new DancerControl(mainSimulation, sourceBodyHandles[LOWER_LEFT_ARM], wristPosition.copy().sub(armOffset), ServoSettings.createDefault(), limbSpringSettings);
        rightHandControl = new DancerControl(mainSimulation, sourceBodyHandles[LOWER_RIGHT_ARM], wristPosition.copy().add(armOffset), ServoSettings.createDefault(), limbSpringSettings);
        mainSimulation.statics.add(new StaticDescription(new Vector3(0, -1.24f, 0), mainSimulation.shapes.add(new Box(1000, 1, 1000))));

        int dancerCount = dancerGridWidth * dancerGridLength;
        handles = new BodyHandle[dancerCount][];
        simulations = new Simulation[dancerCount];
        IConvexShape[] sourceShapes = new IConvexShape[BODY_COUNT];
        for (int j = 0; j < BODY_COUNT; ++j)
            sourceShapes[j] = (IConvexShape) mainSimulation.shapes.getShape(mainSimulation.bodies.getBodyReference(sourceBodyHandles[j]).getCollidable().shape);
        for (int i = 0; i < dancerCount; ++i) {
            CollidableProperty<TFilter> dancerFilters = new CollidableProperty<>();
            // Clothing detail falls off with distance from the main dancer: a static level of detail, but it shows the idea.
            float levelOfDetail = (float) (StrictMath.log(Math.max(1, getDistanceFromMainDancer(i, dancerGridWidth)) - 0.8f) / StrictMath.log(2));
            // Far dancers skip cloth self collision (an infinite minimum distance).
            INarrowPhaseCallbacks callbacks = callbacksFactory.create(dancerFilters, new PairMaterialProperties(0.4f, 20, new SpringSettings(120, 1)),
                    levelOfDetail <= 0.5f ? 3 : Integer.MAX_VALUE);
            Simulation dancerSimulation = Simulation.create(callbacks, new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), dancerSolveDescription, null,
                    new Simulation.AllocationSizes(128, 1, 512));
            BodyHandle[] dancer = new BodyHandle[BODY_COUNT];
            TypedIndex[] shapeIndices = new TypedIndex[BODY_COUNT];
            for (int j = 0; j < BODY_COUNT; ++j) {
                // Left and right limbs share a shape, as in bepu.
                int shareWith = j == UPPER_RIGHT_LEG ? UPPER_LEFT_LEG : j == LOWER_RIGHT_LEG ? LOWER_LEFT_LEG : j == UPPER_RIGHT_ARM ? UPPER_LEFT_ARM
                        : j == LOWER_RIGHT_ARM ? LOWER_LEFT_ARM : -1;
                shapeIndices[j] = shareWith >= 0 ? shapeIndices[shareWith] : dancerSimulation.shapes.add(sourceShapes[j]);
            }
            for (int j : new int[]{HIPS, ABDOMEN, CHEST, HEAD, UPPER_LEFT_LEG, LOWER_LEFT_LEG, UPPER_RIGHT_LEG, LOWER_RIGHT_LEG, UPPER_LEFT_ARM, LOWER_LEFT_ARM,
                    UPPER_RIGHT_ARM, LOWER_RIGHT_ARM})
                dancer[j] = createCopyForDancer(mainSimulation, sourceBodyHandles[j], shapeIndices[j], dancerSimulation, i, dancerGridWidth, dancerFilters, filterForDancerBodies);
            dressUpDancer.dressUp(dancerSimulation, dancerFilters, dancer, i, dancerGridWidth, levelOfDetail);
            handles[i] = dancer;
            simulations[i] = dancerSimulation;
        }
    }

    private static Vector3 mid(Vector3 a, Vector3 b) {
        return new Vector3().add(a, b).scale(0.5f);
    }

    private static BodyHandle addBody(Simulation simulation, IConvexShape shape, RigidPose pose) {
        return simulation.bodies.add(BodyDescription.createDynamic(pose, shape.computeInertia(1), new CollidableDescription(simulation.shapes.add(shape)),
                new BodyActivityDescription(0.01f)));
    }

    /** A kinematic copy of a main dancer body in a dancer simulation, offset to the dancer's spot and never sleeping. */
    private static <TFilter> BodyHandle createCopyForDancer(Simulation sourceSimulation, BodyHandle sourceHandle, TypedIndex shapeIndexInTarget, Simulation targetSimulation,
                                                           int dancerIndex, int dancerGridWidth, CollidableProperty<TFilter> filters, TFilter bodyFilter) {
        BodyDescription source = sourceSimulation.bodies.getBodyReference(sourceHandle).getDescription();
        RigidPose pose = new RigidPose(source.pose.position.copy().add(getOffsetForDancer(dancerIndex, dancerGridWidth)), source.pose.orientation);
        BodyDescription description = BodyDescription.createKinematic(pose, source.velocity,
                new CollidableDescription(shapeIndexInTarget, source.collidable.minimumSpeculativeMargin(), source.collidable.maximumSpeculativeMargin(),
                        source.collidable.continuity()), new BodyActivityDescription(-1, source.activity.minimumTimestepCountUnderThreshold()));
        BodyHandle handle = targetSimulation.bodies.add(description);
        filters.set(handle, bodyFilter);
        return handle;
    }

    private static void connect(Simulation simulation, BodyHandle a, BodyHandle b, Vector3 jointLocation, SpringSettings springSettings,
                                SubgroupCollisionFilter filterA, SubgroupCollisionFilter filterB) {
        RigidPose poseA = simulation.bodies.getBodyReference(a).getPose(), poseB = simulation.bodies.getBodyReference(b).getPose();
        simulation.solver.add(a, b, new BallSocket(Quaternion.transformByConjugate(new Vector3().sub(jointLocation, poseA.position), poseA.orientation, new Vector3()),
                Quaternion.transformByConjugate(new Vector3().sub(jointLocation, poseB.position), poseB.orientation, new Vector3()), springSettings));
        SubgroupCollisionFilter.disableCollision(filterA, filterB);
    }

    private static Quaternion conjugate(Quaternion q) {
        return Quaternion.conjugate(q, new Quaternion());
    }

    private static void createLimb(Simulation simulation, CollidableProperty<SubgroupCollisionFilter> collisionFilters, BodyHandle body, BodyHandle upperLimb,
                                   BodyHandle lowerLimb, Vector3 bodyToUpperJointLocation, Vector3 upperToLowerJointLocation, SpringSettings springSettings,
                                   int groupIndex, int limbSubgroupIndexStart) {
        SubgroupCollisionFilter bodyFilter = collisionFilters.get(body);
        SubgroupCollisionFilter upperFilter = collisionFilters.set(upperLimb, new SubgroupCollisionFilter(groupIndex, limbSubgroupIndexStart));
        SubgroupCollisionFilter lowerFilter = collisionFilters.set(lowerLimb, new SubgroupCollisionFilter(groupIndex, limbSubgroupIndexStart + 1));
        connect(simulation, body, upperLimb, bodyToUpperJointLocation, springSettings, bodyFilter, upperFilter);
        connect(simulation, upperLimb, lowerLimb, upperToLowerJointLocation, springSettings, upperFilter, lowerFilter);
        // Not a full ragdoll, but stop the joints from doing obviously gross things.
        RigidPose bodyPose = simulation.bodies.getBodyReference(body).getPose();
        RigidPose upperPose = simulation.bodies.getBodyReference(upperLimb).getPose();
        RigidPose lowerPose = simulation.bodies.getBodyReference(lowerLimb).getPose();
        Quaternion basis = RagdollScene.createBasis(new Vector3(0, -1, 0), new Vector3(0, 0, 1));
        // Keep the hip from spinning all the way around.
        simulation.solver.add(body, upperLimb, new TwistServo(Quaternion.concatenate(basis, conjugate(bodyPose.orientation)),
                Quaternion.concatenate(basis, conjugate(upperPose.orientation)), 0, new SpringSettings(30, 1), ServoSettings.createDefault()));
        // Stop the knee from flopping every which way.
        simulation.solver.add(upperLimb, lowerLimb, new AngularHinge(Quaternion.transformByConjugate(Vector3.unitX(), upperPose.orientation, new Vector3()),
                Quaternion.transformByConjugate(Vector3.unitX(), lowerPose.orientation, new Vector3()), new SpringSettings(30, 1)));
        // No knee hyperextension.
        simulation.solver.add(upperLimb, lowerLimb, new SwingLimit(Quaternion.transformByConjugate(Vector3.unitZ(), upperPose.orientation, new Vector3()),
                Quaternion.transformByConjugate(Vector3.unitY(), lowerPose.orientation, new Vector3()), (float) Math.PI * 0.4f, new SpringSettings(15, 1)));
    }

    private static void constrainOrientation(Simulation simulation, BodyHandle a, BodyHandle b) {
        Quaternion orientationA = simulation.bodies.getBodyReference(a).getPose().orientation, orientationB = simulation.bodies.getBodyReference(b).getPose().orientation;
        simulation.solver.add(a, b, new AngularServo(Quaternion.concatenate(orientationB, conjugate(orientationA)), new SpringSettings(6, 1), ServoSettings.createDefault()));
    }

    static Vector3 getOffsetForDancer(int i, int dancerGridWidth) {
        float spacing = 2;
        int rowIndex = i / dancerGridWidth, columnIndex = i - rowIndex * dancerGridWidth;
        return new Vector3(dancerGridWidth * spacing / -2 + (columnIndex + 0.5f) * spacing, 0, -2 + rowIndex * -spacing);
    }

    static float getDistanceFromMainDancer(int dancerIndex, int dancerGridWidth) {
        int rowIndex = dancerIndex / dancerGridWidth, columnIndex = dancerIndex - rowIndex * dancerGridWidth;
        float offsetX = columnIndex - (dancerGridWidth / 2 - 0.5f);
        return (float) Math.sqrt(offsetX * offsetX + rowIndex * rowIndex);
    }

    private static float smoothstep(float v) {
        float v2 = v * v;
        return 3 * v2 - 2 * v2 * v;
    }

    private static Vector3 createLegTarget(float t) {
        float z = (float) StrictMath.cos(t * 2 * Math.PI);
        float zOffset = (smoothstep(z * 0.5f + 0.5f) * 2 - 1) * 0.7f;
        float offset = 0.5f + 0.5f * (float) StrictMath.cos(Math.PI + t * 4 * Math.PI);
        float xOffset = -0.2f + 0.4f * offset, yOffset = -0.7f + 0.2f * offset;
        return new Vector3(-xOffset - LEG_OFFSET_X, yOffset, zOffset);
    }

    private static Vector3 createArmTarget(float t) {
        float z = (float) StrictMath.cos(t * 2 * Math.PI);
        float zOffset = smoothstep(z * 0.5f + 0.5f) * 2 - 1;
        float offset = 0.5f + 0.5f * (float) StrictMath.cos(Math.PI + t * 4 * Math.PI);
        float xOffset = -0.2f + 0.6f * offset, yOffset = 0.9f - 0.2f * offset;
        return new Vector3(-xOffset - ARM_OFFSET_X, yOffset, zOffset);
    }

    /** Bepu's HashHelper.Rehash. */
    private static int rehash(int hash) {
        int h = hash * 982451653;
        return Integer.rotateLeft(h, 6) ^ Integer.rotateLeft(h, 13) ^ Integer.rotateLeft(h, 25);
    }

    /** Copies a historical motion state of the main dancer onto a dancer's kinematic bodies and steps its simulation. */
    private void executeDancer(int dancerIndex, float dt) {
        BodyHandle[] dancer = handles[dancerIndex];
        Simulation dancerSimulation = simulations[dancerIndex];
        // Dancers further away lag further behind, plus a little hashed jitter to desynchronize them.
        int framesBack = (int) getDistanceFromMainDancer(dancerIndex, dancerGridWidth) * 8 + 1 + (rehash(dancerIndex) & 0xF);
        int frame = Math.max(0, historyCount - framesBack);
        Vector3 offset = getOffsetForDancer(dancerIndex, dancerGridWidth);
        for (int j = 0; j < BODY_COUNT; ++j) {
            int slot = ((historyStart + frame) % HISTORY_LENGTH) * BODY_COUNT + j;
            BodyReference body = dancerSimulation.bodies.getBodyReference(dancer[j]);
            body.getPose().set(historyPoses[slot]).position.add(offset);
            body.getVelocity().set(historyVelocities[slot]);
        }
        dancerSimulation.timestep(dt);
    }

    /** Drives the main dancer, records its state and steps every background dancer (in parallel if there is a dispatcher). */
    void updateTargets(Simulation mainSimulation, float dt, IThreadDispatcher dispatcher) {
        time += dt;
        Vector3 hipsTarget = new Vector3(0, 0, 3 * (float) StrictMath.sin(time / 4));
        hipsControl.updateTarget(mainSimulation, hipsTarget);
        double scaledTime = time / 3.5;
        float t = (float) (scaledTime - Math.floor(scaledTime));
        float tOffset = (t + 0.5f) % 1;
        Vector3 leftFootLocalTarget = createLegTarget(t), rightFootLocalTarget = createLegTarget(tOffset);
        rightFootLocalTarget.x *= -1;
        leftFootControl.updateTarget(mainSimulation, leftFootLocalTarget.add(hipsTarget));
        rightFootControl.updateTarget(mainSimulation, rightFootLocalTarget.add(hipsTarget));
        Vector3 leftArmLocalTarget = createArmTarget(tOffset), rightArmLocalTarget = createArmTarget(t);
        rightArmLocalTarget.x *= -1;
        leftHandControl.updateTarget(mainSimulation, leftArmLocalTarget.add(hipsTarget));
        rightHandControl.updateTarget(mainSimulation, rightArmLocalTarget.add(hipsTarget));

        // Record the main dancer's latest motion state, dropping the oldest frame once the history is full.
        if (historyCount == HISTORY_LENGTH)
            historyStart = (historyStart + 1) % HISTORY_LENGTH;
        else
            ++historyCount;
        int frame = (historyStart + historyCount - 1) % HISTORY_LENGTH;
        for (int j = 0; j < BODY_COUNT; ++j) {
            BodyReference source = mainSimulation.bodies.getBodyReference(sourceBodyHandles[j]);
            historyPoses[frame * BODY_COUNT + j].set(source.getPose());
            historyVelocities[frame * BODY_COUNT + j].set(source.getVelocity());
        }

        if (dispatcher == null) {
            for (int i = 0; i < simulations.length; ++i)
                executeDancer(i, dt);
        } else {
            AtomicInteger next = new AtomicInteger();
            dispatcher.dispatchWorkers(worker -> {
                int i;
                while ((i = next.getAndIncrement()) < simulations.length)
                    executeDancer(i, dt);
            });
        }
    }

    List<Simulation> simulationList() {
        return List.of(simulations);
    }
}
