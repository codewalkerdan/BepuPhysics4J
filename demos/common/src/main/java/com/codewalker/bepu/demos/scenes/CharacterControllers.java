package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.BodyHandle;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.ConstraintHandle;
import com.codewalker.bepu.physics.DefaultTimestepper;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.PairMaterialProperties;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Dynamic character controllers: each character is a body whose contacts are examined after collision detection to
 * find a support (the deepest contact whose normal is within the maximum slope of up). Supported characters get a
 * motion constraint that drives them across the support and glues them to it; jumping removes it and kicks the
 * character (and a dynamic support) apart. Port of bepu's CharacterControllers.cs; the contact analysis runs on one
 * thread (bepu spreads it over workers when there are many characters).
 */
final class CharacterControllers {
    static final class CharacterController {
        /** Direction the character looks; horizontal movement is relative to it. */
        final Vector3 viewDirection = new Vector3(0, 0, -1);
        /** Target horizontal velocity: x to the right, y forward. */
        float targetVelocityX, targetVelocityY;
        boolean tryJump;
        BodyHandle bodyHandle;
        final Vector3 localUp = new Vector3(0, 1, 0);
        float jumpVelocity, maximumHorizontalForce, maximumVerticalForce, cosMaximumSlope, minimumSupportDepth, minimumSupportContinuationDepth;
        boolean supported;
        CollidableReference support;
        ConstraintHandle motionConstraintHandle;
    }

    private static final class SupportCandidate {
        final Vector3 offsetFromCharacter = new Vector3(), offsetFromSupport = new Vector3(), normal = new Vector3();
        float depth = -Float.MAX_VALUE;
        CollidableReference support;
    }

    private Simulation simulation;
    private final List<CharacterController> characters = new ArrayList<>();
    private int[] bodyHandleToCharacterIndex = new int[0];
    private SupportCandidate[] supportCandidates = new SupportCandidate[0];

    Simulation simulation() {
        return simulation;
    }

    int characterCount() {
        return characters.size();
    }

    void initialize(Simulation simulation) {
        this.simulation = simulation;
        simulation.solver.register(new CharacterMotionConstraints.StaticDescription().createTypeProcessor());
        simulation.solver.register(new CharacterMotionConstraints.DynamicDescription().createTypeProcessor());
        DefaultTimestepper timestepper = (DefaultTimestepper) simulation.timestepper;
        timestepper.beforeCollisionDetection = this::prepareForContacts;
        timestepper.collisionsDetected = this::analyzeContacts;
    }

    CharacterController getCharacterByBodyHandle(BodyHandle bodyHandle) {
        return characters.get(bodyHandleToCharacterIndex[bodyHandle.value()]);
    }

    CharacterController allocateCharacter(BodyHandle bodyHandle) {
        if (bodyHandle.value() >= bodyHandleToCharacterIndex.length) {
            int oldLength = bodyHandleToCharacterIndex.length;
            bodyHandleToCharacterIndex = Arrays.copyOf(bodyHandleToCharacterIndex, Math.max(bodyHandle.value() + 1, oldLength * 2));
            Arrays.fill(bodyHandleToCharacterIndex, oldLength, bodyHandleToCharacterIndex.length, -1);
        }
        if (bodyHandleToCharacterIndex[bodyHandle.value()] >= 0)
            throw new IllegalStateException("Body " + bodyHandle + " already has a character.");
        CharacterController character = new CharacterController();
        character.bodyHandle = bodyHandle;
        bodyHandleToCharacterIndex[bodyHandle.value()] = characters.size();
        characters.add(character);
        return character;
    }

    void removeCharacterByBodyHandle(BodyHandle bodyHandle) {
        int characterIndex = bodyHandleToCharacterIndex[bodyHandle.value()];
        bodyHandleToCharacterIndex[bodyHandle.value()] = -1;
        int last = characters.size() - 1;
        CharacterController moved = characters.remove(last);
        if (characterIndex < last) {
            characters.set(characterIndex, moved);
            bodyHandleToCharacterIndex[moved.bodyHandle.value()] = characterIndex;
        }
    }

    private final ThreadLocal<Vector3> upScratch = ThreadLocal.withInitial(Vector3::new);

    /** Records the support candidate a manifold offers the character, if any; returns whether the collidable is a character. */
    private boolean tryReportContacts(CollidableReference characterCollidable, CollidableReference supportCollidable, CollidablePair pair, IContactManifold manifold) {
        if (characterCollidable.mobility() != CollidableMobility.DYNAMIC || characterCollidable.rawHandleValue() >= bodyHandleToCharacterIndex.length)
            return false;
        int characterIndex = bodyHandleToCharacterIndex[characterCollidable.rawHandleValue()];
        if (characterIndex < 0)
            return false;
        CharacterController character = characters.get(characterIndex);
        Vector3 up = Quaternion.transform(character.localUp, simulation.bodies.getBodyReference(character.bodyHandle).getPose().orientation, upScratch.get());
        // Normals point from B to A; flip them when the character is B so they point toward the character.
        boolean characterIsB = pair.b().packed() == characterCollidable.packed();
        float maximumDepth = -Float.MAX_VALUE;
        int maximumDepthIndex = -1;
        if (manifold.isConvex()) {
            float normalUpDot = manifold.getNormal(0).dot(up);
            if ((characterIsB ? -normalUpDot : normalUpDot) > character.cosMaximumSlope) {
                for (int i = 0; i < manifold.count(); ++i) {
                    if (manifold.getDepth(i) > maximumDepth) {
                        maximumDepth = manifold.getDepth(i);
                        maximumDepthIndex = i;
                    }
                }
            }
        } else {
            for (int i = 0; i < manifold.count(); ++i) {
                if (manifold.getDepth(i) > maximumDepth) {
                    float upDot = manifold.getNormal(i).dot(up);
                    if ((characterIsB ? -upDot : upDot) > character.cosMaximumSlope) {
                        maximumDepth = manifold.getDepth(i);
                        maximumDepthIndex = i;
                    }
                }
            }
        }
        if (maximumDepthIndex >= 0 && (maximumDepth >= character.minimumSupportDepth || (character.supported && maximumDepth > character.minimumSupportContinuationDepth))) {
            SupportCandidate candidate = supportCandidates[characterIndex];
            synchronized (candidate) {
                if (candidate.depth < maximumDepth) {
                    candidate.depth = maximumDepth;
                    Vector3 offset = manifold.getOffset(maximumDepthIndex);
                    Vector3 normal = manifold.getNormal(maximumDepthIndex);
                    Vector3 offsetB = manifold.getOffsetB();
                    if (characterIsB) {
                        candidate.normal.set(normal).negate();
                        candidate.offsetFromCharacter.set(offset).sub(offsetB);
                        candidate.offsetFromSupport.set(offset);
                    } else {
                        candidate.normal.set(normal);
                        candidate.offsetFromCharacter.set(offset);
                        candidate.offsetFromSupport.set(offset).sub(offsetB);
                    }
                    candidate.support = supportCollidable;
                }
            }
        }
        return true;
    }

    /** Call from the narrow phase callbacks' {@code configureContactManifold}; characters get frictionless contacts. */
    boolean tryReportContacts(CollidablePair pair, IContactManifold manifold, PairMaterialProperties materialProperties) {
        if (manifold.count() == 0)
            return false;
        boolean aIsCharacter = tryReportContacts(pair.a(), pair.b(), pair, manifold);
        boolean bIsCharacter = tryReportContacts(pair.b(), pair.a(), pair, manifold);
        if (aIsCharacter || bIsCharacter) {
            // The motion constraint handles friction.
            materialProperties.frictionCoefficient = 0;
            return true;
        }
        return false;
    }

    /**
     * Resets the support candidates and stretches awake characters' bounding boxes downward so the narrow phase finds
     * supports a little below them (bounding boxes were just predicted).
     */
    private void prepareForContacts() {
        if (supportCandidates.length < characters.size()) {
            int oldLength = supportCandidates.length;
            supportCandidates = Arrays.copyOf(supportCandidates, characters.size());
            for (int i = oldLength; i < supportCandidates.length; ++i)
                supportCandidates[i] = new SupportCandidate();
        }
        for (SupportCandidate candidate : supportCandidates)
            candidate.depth = -Float.MAX_VALUE;
        Vector3 min = new Vector3(), max = new Vector3(), expansion = new Vector3();
        for (CharacterController character : characters) {
            BodyReference body = simulation.bodies.getBodyReference(character.bodyHandle);
            if (!body.isAwake())
                continue;
            int broadPhaseIndex = body.getCollidable().broadPhaseIndex;
            simulation.broadPhase.getActiveBounds(broadPhaseIndex, min, max);
            Quaternion.transform(character.localUp, body.getPose().orientation, expansion).scale(character.minimumSupportContinuationDepth);
            min.add(Math.min(0, expansion.x), Math.min(0, expansion.y), Math.min(0, expansion.z));
            max.add(Math.max(0, expansion.x), Math.max(0, expansion.y), Math.max(0, expansion.z));
            simulation.broadPhase.setActiveBoundsWithoutRefit(broadPhaseIndex, min, max);
        }
    }

    private record PendingStatic(CharacterController character, CharacterMotionConstraints.StaticDescription description) {
    }

    private record PendingDynamic(CharacterController character, CharacterMotionConstraints.DynamicDescription description) {
    }

    private record Jump(BodyHandle character, Vector3 characterVelocityChange, BodyHandle support, Vector3 supportImpulseOffset) {
    }

    private boolean isMotionConstraint(ConstraintHandle handle) {
        if (handle == null || !simulation.solver.constraintExists(handle))
            return false;
        int typeId = simulation.solver.getConstraintTypeId(handle.value());
        return typeId == CharacterMotionConstraints.STATIC_TYPE_ID || typeId == CharacterMotionConstraints.DYNAMIC_TYPE_ID;
    }

    /** Turns each character's best support candidate into a new, updated or removed motion constraint, or a jump. */
    private void analyzeContacts() {
        List<ConstraintHandle> toRemove = new ArrayList<>();
        List<PendingStatic> staticToAdd = new ArrayList<>();
        List<PendingDynamic> dynamicToAdd = new ArrayList<>();
        List<Jump> jumps = new ArrayList<>();
        for (int characterIndex = 0; characterIndex < characters.size(); ++characterIndex) {
            CharacterController character = characters.get(characterIndex);
            BodyReference body = simulation.bodies.getBodyReference(character.bodyHandle);
            if (body.isAwake()) {
                SupportCandidate candidate = supportCandidates[characterIndex];
                boolean hasCandidate = candidate.depth > -Float.MAX_VALUE;
                // The constraint might have been removed by someone else (or its handle reused by another constraint).
                if (character.supported && !isMotionConstraint(character.motionConstraintHandle))
                    character.supported = false;
                boolean shouldRemove = character.supported && (character.tryJump || !hasCandidate || character.support.packed() != candidate.support.packed());
                if (shouldRemove)
                    toRemove.add(character.motionConstraintHandle);
                Vector3 up = Quaternion.transform(character.localUp, body.getPose().orientation, new Vector3());
                if (hasCandidate && character.tryJump) {
                    float characterUpVelocity = body.getVelocity().linear.dot(up);
                    // Jumping should work the same on moving supports, so measure relative to the support's velocity.
                    if (character.support != null && character.support.mobility() != CollidableMobility.STATIC) {
                        BodyReference supportBody = simulation.bodies.getBodyReference(character.support.bodyHandle());
                        BodyVelocity supportVelocity = supportBody.getVelocity();
                        Vector3 supportContactVelocity = new Vector3().cross(supportVelocity.angular, candidate.offsetFromSupport).add(supportVelocity.linear);
                        float supportUpVelocity = supportContactVelocity.dot(up);
                        Vector3 velocityChange = up.copy().scale(Math.max(0, character.jumpVelocity - (characterUpVelocity - supportUpVelocity)));
                        boolean dynamicSupport = character.support.mobility() == CollidableMobility.DYNAMIC;
                        jumps.add(new Jump(character.bodyHandle, velocityChange, dynamicSupport ? character.support.bodyHandle() : null, candidate.offsetFromSupport.copy()));
                    } else {
                        jumps.add(new Jump(character.bodyHandle, up.copy().scale(Math.max(0, character.jumpVelocity - characterUpVelocity)), null, null));
                    }
                    character.supported = false;
                } else if (hasCandidate) {
                    // The surface basis: Y is the support normal, Z is the view direction projected along up onto the surface plane.
                    Matrix3x3 surfaceBasis = new Matrix3x3();
                    surfaceBasis.y.set(candidate.normal);
                    float rayDistance = character.viewDirection.dot(surfaceBasis.y);
                    float rayVelocity = up.dot(surfaceBasis.y);
                    surfaceBasis.z.set(up).scale(rayDistance / rayVelocity).sub(character.viewDirection);
                    float zLengthSquared = surfaceBasis.z.lengthSquared();
                    if (zLengthSquared > 1e-12f) {
                        surfaceBasis.z.scale(1 / (float) Math.sqrt(zLengthSquared));
                    } else {
                        Quaternion rotation = Quaternion.getQuaternionBetweenNormalizedVectors(Vector3.unitY(), surfaceBasis.y, new Quaternion());
                        Quaternion.transformUnitZ(rotation, surfaceBasis.z);
                    }
                    surfaceBasis.x.cross(surfaceBasis.y, surfaceBasis.z);
                    CharacterMotionConstraints.Description description;
                    boolean dynamicSupport = candidate.support.mobility() != CollidableMobility.STATIC;
                    if (dynamicSupport) {
                        CharacterMotionConstraints.DynamicDescription dynamicDescription = new CharacterMotionConstraints.DynamicDescription();
                        dynamicDescription.offsetFromSupportToSupportPoint.set(candidate.offsetFromSupport);
                        description = dynamicDescription;
                    } else {
                        description = new CharacterMotionConstraints.StaticDescription();
                    }
                    description.maximumHorizontalForce = character.maximumHorizontalForce;
                    description.maximumVerticalForce = character.maximumVerticalForce;
                    description.offsetFromCharacterToSupportPoint.set(candidate.offsetFromCharacter);
                    Quaternion.createFromRotationMatrix(surfaceBasis, description.surfaceBasis);
                    description.targetVelocityX = character.targetVelocityX;
                    description.targetVelocityY = character.targetVelocityY;
                    description.depth = candidate.depth;
                    if (character.supported && !shouldRemove) {
                        // Same support and the constraint type matches the support's mobility (supports only change through removal).
                        simulation.solver.applyDescriptionWithoutWaking(character.motionConstraintHandle.value(), description);
                    } else if (dynamicSupport) {
                        dynamicToAdd.add(new PendingDynamic(character, (CharacterMotionConstraints.DynamicDescription) description));
                    } else {
                        staticToAdd.add(new PendingStatic(character, (CharacterMotionConstraints.StaticDescription) description));
                    }
                    character.supported = true;
                    character.support = candidate.support;
                } else {
                    character.supported = false;
                }
            }
            character.tryJump = false;
        }
        for (ConstraintHandle handle : toRemove)
            simulation.solver.remove(handle);
        for (PendingStatic pending : staticToAdd)
            pending.character().motionConstraintHandle = simulation.solver.add(pending.character().bodyHandle, pending.description());
        for (PendingDynamic pending : dynamicToAdd)
            pending.character().motionConstraintHandle = simulation.solver.add(pending.character().bodyHandle, pending.character().support.bodyHandle(), pending.description());
        for (Jump jump : jumps) {
            BodyReference characterBody = simulation.bodies.getBodyReference(jump.character());
            characterBody.getVelocity().linear.add(jump.characterVelocityChange());
            if (jump.support() != null) {
                // Push the support down with the opposite impulse.
                Vector3 impulse = jump.characterVelocityChange().copy().scale(-1 / characterBody.getLocalInertia().inverseMass);
                simulation.bodies.getBodyReference(jump.support()).applyImpulse(impulse, jump.supportImpulseOffset());
            }
        }
    }
}
