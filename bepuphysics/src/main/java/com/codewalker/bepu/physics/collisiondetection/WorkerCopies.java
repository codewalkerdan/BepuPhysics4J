package com.codewalker.bepu.physics.collisiondetection;

/** Creates per worker copies of objects that keep scratch in fields, through their no-argument constructors. */
public final class WorkerCopies {
    private WorkerCopies() {
    }

    @SuppressWarnings("unchecked")
    public static <T> T create(T original) {
        try {
            var constructor = original.getClass().getDeclaredConstructor();
            constructor.setAccessible(true);
            return (T) constructor.newInstance();
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException(original.getClass().getName() + " has no no-argument constructor; override createWorkerCopy.", e);
        }
    }
}
