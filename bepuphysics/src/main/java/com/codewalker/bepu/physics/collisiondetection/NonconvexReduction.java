package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;

/**
 * Combines the convex manifolds of a compound pair's child pairs into one manifold, keeping the most distinctive
 * contacts when there are more than {@link NonconvexContactManifold#MAXIMUM_CONTACT_COUNT}. Port of
 * BepuPhysics.CollisionDetection.NonconvexReduction (the batcher continuation reduced to a reusable scratch object).
 */
public final class NonconvexReduction {
    /** One child pair's manifold and where its children sit. Port of NonconvexReductionChild. */
    public static final class Child {
        /** Manifold between the child pair, offsets relative to child A (until {@link #flush} makes them relative to A). */
        public final ConvexContactManifold manifold = new ConvexContactManifold();
        /** Offset from collidable A's position to child A's position. */
        public final Vector3 offsetA = new Vector3();
        public int childIndexA;
        /** Offset from collidable B's position to child B's position. */
        public final Vector3 offsetB = new Vector3();
        public int childIndexB;
    }

    private final ArrayList<Child> children = new ArrayList<>();
    private int childCount;

    /** Starts a new reduction. */
    public void reset() {
        childCount = 0;
    }

    public int childCount() {
        return childCount;
    }

    public Child get(int index) {
        return children.get(index);
    }

    /** Appends a child (with an empty manifold) and returns it. */
    public Child allocate() {
        if (childCount == children.size())
            children.add(new Child());
        Child child = children.get(childCount++);
        child.manifold.count = 0;
        child.offsetA.setZero();
        child.offsetB.setZero();
        child.childIndexA = 0;
        child.childIndexB = 0;
        return child;
    }

    private static void addContact(Child child, int contactIndexInChild, NonconvexContactManifold target) {
        ConvexContactManifold.Contact contact = child.manifold.contacts[contactIndexInChild];
        NonconvexContactManifold.Contact t = target.allocate();
        t.offset.set(contact.offset);
        t.depth = contact.depth;
        t.normal.set(child.manifold.normal);
        // Mix the child indices into the feature id so contacts from different child pairs don't collide.
        t.featureId = contact.featureId ^ ((child.childIndexA << 8) ^ (child.childIndexB << 16));
    }

    private static float computeDistinctiveness(ConvexContactManifold.Contact candidate, Vector3 contactNormal, NonconvexContactManifold.Contact reducedContact,
                                                float distanceSquaredInterpolationMin, float inverseDistanceSquaredInterpolationSpan, float depthScale) {
        // Contacts are distinct if their normals differ, or their positions are far apart (relative to the manifold's
        // extent). Deeper contacts are preferred.
        float normalDot = Vector3.dot(contactNormal, reducedContact.normal);
        final float normalInterpolationSpan = -0.99999f;
        float normalDistinctiveness = (normalDot - 0.99999f) * (1f / normalInterpolationSpan);
        float offsetDistinctiveness = (Vector3.distanceSquared(reducedContact.offset, candidate.offset) - distanceSquaredInterpolationMin) * inverseDistanceSquaredInterpolationSpan;
        float combinedDistinctiveness = normalDistinctiveness * offsetDistinctiveness;
        float distinctiveness = offsetDistinctiveness > normalDistinctiveness ? offsetDistinctiveness : normalDistinctiveness;
        if (distinctiveness < combinedDistinctiveness)
            distinctiveness = combinedDistinctiveness;
        if (distinctiveness <= 0) {
            distinctiveness = 0;
        } else {
            float depthMultiplier = 1 + candidate.depth * depthScale;
            if (depthMultiplier < 0.01f)
                depthMultiplier = 0.01f;
            distinctiveness *= depthMultiplier;
        }
        return distinctiveness;
    }

    // Remaining candidates: child index, contact index, distinctiveness (parallel arrays).
    private int[] candidateChild = new int[16];
    private int[] candidateContact = new int[16];
    private float[] candidateDistinctiveness = new float[16];
    private int candidateCount;

    private void removeCandidate(int index) {
        --candidateCount;
        if (index < candidateCount) {
            candidateChild[index] = candidateChild[candidateCount];
            candidateContact[index] = candidateContact[candidateCount];
            candidateDistinctiveness[index] = candidateDistinctiveness[candidateCount];
        }
    }

    private void useContact(int index, NonconvexContactManifold manifold) {
        addContact(children.get(candidateChild[index]), candidateContact[index], manifold);
        removeCandidate(index);
    }

    /** Port of NonconvexReduction.ChooseMostDistinct. */
    private void chooseMostDistinct(NonconvexContactManifold manifold) {
        // Pick an extreme point along an arbitrary axis to measure the manifold's extent from.
        float extentAxisX = 0.280454652f, extentAxisY = 0.55873544499f, extentAxisZ = 0.7804869574f;
        float minimumExtent = Float.MAX_VALUE;
        Vector3 minimumExtentPosition = new Vector3();
        for (int i = 0; i < childCount; ++i) {
            ConvexContactManifold m = children.get(i).manifold;
            for (int j = 0; j < m.count; ++j) {
                Vector3 position = m.contacts[j].offset;
                float extent = position.x * extentAxisX + position.y * extentAxisY + position.z * extentAxisZ;
                if (extent < minimumExtent) {
                    minimumExtent = extent;
                    minimumExtentPosition.set(position);
                }
            }
        }
        float maximumDistanceSquared = 0;
        for (int i = 0; i < childCount; ++i) {
            ConvexContactManifold m = children.get(i).manifold;
            for (int j = 0; j < m.count; ++j) {
                float distanceSquared = Vector3.distanceSquared(m.contacts[j].offset, minimumExtentPosition);
                if (distanceSquared > maximumDistanceSquared)
                    maximumDistanceSquared = distanceSquared;
            }
        }
        float maximumDistance = (float) Math.sqrt(maximumDistanceSquared);
        float initialBestScore = -Float.MAX_VALUE;
        int initialBestScoreIndex = 0;
        int maximumCandidateCount = childCount * 4;
        if (candidateChild.length < maximumCandidateCount) {
            candidateChild = new int[maximumCandidateCount];
            candidateContact = new int[maximumCandidateCount];
            candidateDistinctiveness = new float[maximumCandidateCount];
        }
        candidateCount = 0;
        float extremityScale = maximumDistance * 5e-3f;
        for (int childIndex = 0; childIndex < childCount; ++childIndex) {
            ConvexContactManifold m = children.get(childIndex).manifold;
            for (int contactIndex = 0; contactIndex < m.count; ++contactIndex) {
                ConvexContactManifold.Contact contact = m.contacts[contactIndex];
                // Start with the deepest contact, nudged toward the extreme so ties pick a boundary contact.
                float candidateScore;
                if (contact.depth >= 0) {
                    float extent = contact.offset.x * extentAxisX + contact.offset.y * extentAxisY + contact.offset.z * extentAxisZ - minimumExtent;
                    candidateScore = contact.depth + extent * extremityScale;
                } else {
                    candidateScore = contact.depth;
                }
                if (candidateScore > initialBestScore) {
                    initialBestScore = candidateScore;
                    initialBestScoreIndex = candidateCount;
                }
                candidateChild[candidateCount] = childIndex;
                candidateContact[candidateCount] = contactIndex;
                candidateDistinctiveness[candidateCount] = Float.MAX_VALUE;
                ++candidateCount;
            }
        }
        useContact(initialBestScoreIndex, manifold);

        float distanceSquaredInterpolationMin = maximumDistanceSquared * (1e-3f * 1e-3f);
        float inverseDistanceSquaredInterpolationSpan = 1f / maximumDistanceSquared;
        float depthScale = 400f / maximumDistance;
        while (candidateCount > 0 && manifold.count < NonconvexContactManifold.MAXIMUM_CONTACT_COUNT) {
            // Each remaining contact's distinctiveness is its minimum against every contact chosen so far; only the
            // latest addition needs to be checked.
            NonconvexContactManifold.Contact reducedContact = manifold.contacts[manifold.count - 1];
            float bestScore = -1;
            int bestScoreIndex = -1;
            for (int i = 0; i < candidateCount; ++i) {
                Child child = children.get(candidateChild[i]);
                ConvexContactManifold.Contact childContact = child.manifold.contacts[candidateContact[i]];
                float distinctiveness = computeDistinctiveness(childContact, child.manifold.normal, reducedContact, distanceSquaredInterpolationMin, inverseDistanceSquaredInterpolationSpan, depthScale);
                if (distinctiveness <= 0) {
                    // Redundant with a chosen contact; it can never be chosen.
                    removeCandidate(i);
                    --i;
                } else {
                    if (distinctiveness < candidateDistinctiveness[i])
                        candidateDistinctiveness[i] = distinctiveness;
                    if (candidateDistinctiveness[i] > bestScore) {
                        bestScore = candidateDistinctiveness[i];
                        bestScoreIndex = i;
                    }
                }
            }
            if (bestScoreIndex >= 0)
                useContact(bestScoreIndex, manifold);
        }
    }

    /**
     * Port of NonconvexReduction.Flush. Moves the child contacts into collidable A's space and produces the pair's
     * manifold: the single populated child's convex manifold as is (in {@code convexResult}), or a nonconvex manifold of
     * up to 4 contacts (in {@code nonconvexResult}). With no populated child, returns {@code convexResult} with no
     * contacts.
     *
     * @param offsetB offset from collidable A to collidable B, stored as the result's offsetB
     */
    public IContactManifold flush(Vector3 offsetB, ConvexContactManifold convexResult, NonconvexContactManifold nonconvexResult) {
        int populatedChildManifolds = 0;
        int samplePopulatedChildIndex = 0;
        int totalContactCount = 0;
        for (int i = 0; i < childCount; ++i) {
            Child child = children.get(i);
            int childManifoldCount = child.manifold.count;
            if (childManifoldCount > 0) {
                totalContactCount += childManifoldCount;
                ++populatedChildManifolds;
                samplePopulatedChildIndex = i;
                for (int j = 0; j < childManifoldCount; ++j)
                    child.manifold.contacts[j].offset.add(child.offsetA);
            }
        }
        if (populatedChildManifolds > 1) {
            nonconvexResult.count = 0;
            if (totalContactCount <= NonconvexContactManifold.MAXIMUM_CONTACT_COUNT) {
                for (int i = 0; i < childCount; ++i) {
                    Child child = children.get(i);
                    for (int j = 0; j < child.manifold.count; ++j)
                        addContact(child, j, nonconvexResult);
                }
            } else {
                chooseMostDistinct(nonconvexResult);
            }
            nonconvexResult.offsetB.set(offsetB);
            return nonconvexResult;
        }
        if (childCount == 0) {
            convexResult.count = 0;
        } else {
            convexResult.set(children.get(samplePopulatedChildIndex).manifold);
        }
        convexResult.offsetB.set(offsetB);
        return convexResult;
    }
}
