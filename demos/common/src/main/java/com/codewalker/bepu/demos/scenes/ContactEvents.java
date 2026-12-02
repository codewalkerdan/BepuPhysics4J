package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.physics.DefaultTimestepper;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidablePair;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.physics.collisiondetection.NarrowPhase;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * Contact events (contact added/removed, started/stopped touching, pair created/ended) built on the narrow phase
 * callbacks: call {@link #handleManifold} from {@code configureContactManifold} and {@link #flush()} after each
 * timestep. The library has no built-in events; this shows one way to make them. Port of bepu's ContactEvents (from the
 * ContactEventsDemo), with per-listener collision lists that are only changed structurally in {@link #flush()}.
 */
final class ContactEvents {
    /** Receives a listener's events. Handlers may be called from several worker threads at once. */
    interface Handler {
        default void onContactAdded(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, Vector3 contactOffset, Vector3 contactNormal,
                                    float depth, int featureId, int contactIndex, int workerIndex) {
        }

        /** The manifold is empty when the pair ended. */
        default void onContactRemoved(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int removedFeatureId, int workerIndex) {
        }

        default void onStartedTouching(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int workerIndex) {
        }

        default void onTouching(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int workerIndex) {
        }

        default void onStoppedTouching(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int workerIndex) {
        }

        default void onPairCreated(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int workerIndex) {
        }

        default void onPairUpdated(CollidableReference eventSource, CollidablePair pair, IContactManifold manifold, int workerIndex) {
        }

        default void onPairEnded(CollidableReference eventSource, CollidablePair pair) {
        }
    }

    private static final class PreviousCollision {
        CollidableReference collidable;
        boolean fresh, wasTouching;
        int contactCount;
        final int[] featureIds = new int[4];
    }

    private static final class Listener {
        final CollidableReference source;
        final Handler handler;
        final List<PreviousCollision> previousCollisions = new ArrayList<>();

        Listener(CollidableReference source, Handler handler) {
            this.source = source;
            this.handler = handler;
        }
    }

    private record PendingAdd(Listener listener, PreviousCollision collision) {
    }

    private Simulation simulation;
    /** Keyed by packed collidable reference; only changed outside of timesteps. */
    private final Map<Integer, Listener> listeners = new HashMap<>();
    private final ConcurrentLinkedQueue<PendingAdd> pendingAdds = new ConcurrentLinkedQueue<>();

    /** Hooks freshness tracking into the simulation's timestepper (must be the {@link DefaultTimestepper}). */
    void initialize(Simulation simulation) {
        this.simulation = simulation;
        ((DefaultTimestepper) simulation.timestepper).beforeCollisionDetection = this::setFreshnessForCurrentActivityStatus;
    }

    void register(CollidableReference collidable, Handler handler) {
        if (listeners.putIfAbsent(collidable.packed(), new Listener(collidable, handler)) != null)
            throw new IllegalStateException("Already registered: " + collidable);
    }

    void unregister(CollidableReference collidable) {
        listeners.remove(collidable.packed());
    }

    boolean isListener(CollidableReference collidable) {
        return listeners.containsKey(collidable.packed());
    }

    private boolean isSleeping(CollidableReference collidable) {
        return collidable.mobility() != CollidableMobility.STATIC && simulation.bodies.handleToSetIndex[collidable.rawHandleValue()] > 0;
    }

    /**
     * Sleeping pairs are not updated by the narrow phase, so they stay fresh while either side sleeps; awake pairs must be
     * refreshed by this step's collision detection.
     */
    private void setFreshnessForCurrentActivityStatus() {
        for (Listener listener : listeners.values()) {
            CollidableReference source = listener.source;
            boolean sourceExpectsUpdates = source.mobility() != CollidableMobility.STATIC && !isSleeping(source);
            for (PreviousCollision collision : listener.previousCollisions)
                collision.fresh = !sourceExpectsUpdates && (collision.collidable.mobility() == CollidableMobility.STATIC || isSleeping(collision.collidable));
        }
    }

    private static void updatePreviousCollision(PreviousCollision collision, IContactManifold manifold, boolean isTouching) {
        int count = Math.min(4, manifold.count());
        for (int j = 0; j < count; ++j)
            collision.featureIds[j] = manifold.getFeatureId(j);
        collision.contactCount = count;
        collision.fresh = true;
        collision.wasTouching = isTouching;
    }

    private void handleManifoldForCollidable(int workerIndex, CollidableReference source, CollidableReference other, CollidablePair pair, IContactManifold manifold) {
        Listener listener = listeners.get(source.packed());
        if (listener == null)
            return;
        Handler handler = listener.handler;
        boolean isTouching = false;
        PreviousCollision collision = null;
        for (PreviousCollision candidate : listener.previousCollisions) {
            if (candidate.collidable.packed() == other.packed()) {
                collision = candidate;
                break;
            }
        }
        if (collision != null) {
            int previousContactsStillExist = 0;
            for (int contactIndex = 0; contactIndex < manifold.count(); ++contactIndex) {
                int featureId = manifold.getFeatureId(contactIndex);
                boolean featureIdWasInPreviousCollision = false;
                for (int previousContactIndex = 0; previousContactIndex < collision.contactCount; ++previousContactIndex) {
                    if (featureId == collision.featureIds[previousContactIndex]) {
                        featureIdWasInPreviousCollision = true;
                        previousContactsStillExist |= 1 << previousContactIndex;
                        break;
                    }
                }
                if (!featureIdWasInPreviousCollision)
                    handler.onContactAdded(source, pair, manifold, manifold.getOffset(contactIndex), manifold.getNormal(contactIndex), manifold.getDepth(contactIndex),
                            featureId, contactIndex, workerIndex);
                if (manifold.getDepth(contactIndex) >= 0)
                    isTouching = true;
            }
            if (previousContactsStillExist != (1 << collision.contactCount) - 1) {
                for (int previousContactIndex = 0; previousContactIndex < collision.contactCount; ++previousContactIndex)
                    if ((previousContactsStillExist & (1 << previousContactIndex)) == 0)
                        handler.onContactRemoved(source, pair, manifold, collision.featureIds[previousContactIndex], workerIndex);
            }
            if (!collision.wasTouching && isTouching)
                handler.onStartedTouching(source, pair, manifold, workerIndex);
            else if (collision.wasTouching && !isTouching)
                handler.onStoppedTouching(source, pair, manifold, workerIndex);
            if (isTouching)
                handler.onTouching(source, pair, manifold, workerIndex);
            updatePreviousCollision(collision, manifold, isTouching);
        } else {
            // New pair: the collision joins the listener's list in flush, so worker threads never resize it.
            PreviousCollision added = new PreviousCollision();
            added.collidable = other;
            handler.onPairCreated(source, pair, manifold, workerIndex);
            for (int i = 0; i < manifold.count(); ++i) {
                float depth = manifold.getDepth(i);
                handler.onContactAdded(source, pair, manifold, manifold.getOffset(i), manifold.getNormal(i), depth, manifold.getFeatureId(i), i, workerIndex);
                if (depth >= 0)
                    isTouching = true;
            }
            if (isTouching) {
                handler.onStartedTouching(source, pair, manifold, workerIndex);
                handler.onTouching(source, pair, manifold, workerIndex);
            }
            updatePreviousCollision(added, manifold, isTouching);
            pendingAdds.add(new PendingAdd(listener, added));
        }
        handler.onPairUpdated(source, pair, manifold, workerIndex);
    }

    /** Call from the narrow phase callbacks' {@code configureContactManifold}. */
    void handleManifold(int workerIndex, CollidablePair pair, IContactManifold manifold) {
        handleManifoldForCollidable(workerIndex, pair.a(), pair.b(), pair, manifold);
        handleManifoldForCollidable(workerIndex, pair.b(), pair.a(), pair, manifold);
    }

    /** Raises removal events for pairs that weren't refreshed by the last timestep and records new pairs. */
    void flush() {
        for (Listener listener : listeners.values()) {
            List<PreviousCollision> collisions = listener.previousCollisions;
            for (int j = collisions.size() - 1; j >= 0; --j) {
                PreviousCollision collision = collisions.get(j);
                if (!collision.fresh) {
                    CollidablePair pair = CollidablePair.fromPacked(NarrowPhase.sortForPair(listener.source.packed(), collision.collidable.packed()));
                    if (collision.contactCount > 0) {
                        for (int i = 0; i < collision.contactCount; ++i)
                            listener.handler.onContactRemoved(listener.source, pair, null, collision.featureIds[i], 0);
                        if (collision.wasTouching)
                            listener.handler.onStoppedTouching(listener.source, pair, null, 0);
                    }
                    listener.handler.onPairEnded(collision.collidable, pair);
                    // Swap removal, like bepu's FastRemoveAt.
                    collisions.set(j, collisions.get(collisions.size() - 1));
                    collisions.remove(collisions.size() - 1);
                } else {
                    collision.fresh = false;
                }
            }
        }
        PendingAdd add;
        while ((add = pendingAdds.poll()) != null)
            add.listener().previousCollisions.add(add.collision());
    }
}
