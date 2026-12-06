/*
 * Scandium Scanner - 3D scanning on Linux with the Revopoint MINI and the Kinect for Xbox 360
 * Copyright (C) 2026 Henrik Wetterström
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If not,
 * see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
package scandium;

import java.lang.management.GarbageCollectorMXBean;
import java.lang.management.ManagementFactory;
import java.lang.management.MemoryUsage;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.Consumer;

import javax.management.NotificationEmitter;
import javax.management.openmbean.CompositeData;

import com.sun.management.GarbageCollectionNotificationInfo;

/**
 * Watches Java heap usage and reacts when it runs low or runs out.
 *
 * <p>"Low" is judged from heap usage measured right after garbage collection (the live data that
 * can't be freed), not from the instantaneous figure, which swings with garbage between GCs.
 *
 * <ul>
 *   <li>{@link Level#LOW}: at least {@value #LOW_FRACTION} of the heap is live. Listeners are told.</li>
 *   <li>{@link Level#CRITICAL}: at least {@value #CRITICAL_FRACTION}. Registered releasers run to drop
 *       caches.</li>
 *   <li>{@code OutOfMemoryError}: {@link #outOfMemory} frees an emergency reserve so the UI can still
 *       respond, runs the releasers and notifies listeners. The reserve is reallocated once memory
 *       has recovered.</li>
 * </ul>
 */
public final class MemoryGuard {

    public enum Level { OK, LOW, CRITICAL, OUT_OF_MEMORY }

    public static final double LOW_FRACTION = 0.80;
    public static final double CRITICAL_FRACTION = 0.92;
    private static final int RESERVE_BYTES = 64 << 20;

    /** Snapshot of heap state. All sizes in bytes. */
    public record Status(long used, long committed, long max, long liveAfterGc, Level level) {
        public double usedFraction() {
            return max > 0 ? (double) used / max : 0;
        }

        public double liveFraction() {
            return max > 0 ? (double) liveAfterGc / max : 0;
        }
    }

    private static final MemoryGuard INSTANCE = new MemoryGuard();

    private final List<Runnable> releasers = new CopyOnWriteArrayList<>();
    private final List<Consumer<String>> levelListeners = new CopyOnWriteArrayList<>();
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile byte[] reserve = new byte[RESERVE_BYTES];
    private volatile Level level = Level.OK;
    private final java.util.concurrent.atomic.AtomicLong oomCount = new java.util.concurrent.atomic.AtomicLong();
    private volatile String lastOomWhere = "";
    /** Total heap in use right after the most recent GC, or -1 before the first GC. */
    private volatile long liveAfterGc = -1;

    private MemoryGuard() {
        // Every GC (young or old) reports heap usage afterwards: that is the live-data estimate.
        var heapPools = new java.util.HashSet<String>();
        for (var pool : ManagementFactory.getMemoryPoolMXBeans()) {
            if (pool.getType() == java.lang.management.MemoryType.HEAP) {
                heapPools.add(pool.getName());
            }
        }
        for (GarbageCollectorMXBean gc : ManagementFactory.getGarbageCollectorMXBeans()) {
            if (gc instanceof NotificationEmitter emitter) {
                emitter.addNotificationListener((n, _) -> {
                    if (!GarbageCollectionNotificationInfo.GARBAGE_COLLECTION_NOTIFICATION.equals(n.getType())) {
                        return;
                    }
                    var info = GarbageCollectionNotificationInfo.from((CompositeData) n.getUserData());
                    long sum = 0;
                    for (var e : info.getGcInfo().getMemoryUsageAfterGc().entrySet()) {
                        if (heapPools.contains(e.getKey())) {
                            sum += e.getValue().getUsed();
                        }
                    }
                    liveAfterGc = sum;
                }, null, null);
            }
        }
    }

    public static MemoryGuard get() {
        return INSTANCE;
    }

    /** Adds a callback that frees memory (caches, history buffers). Must be quick and thread-safe. */
    public void addReleaser(Runnable r) {
        releasers.add(r);
    }

    /** Called with a human-readable message whenever the level changes (from any thread). */
    public void addLevelListener(Consumer<String> l) {
        levelListeners.add(l);
    }

    public Level level() {
        return level;
    }

    public long oomCount() {
        return oomCount.get();
    }

    public String lastOomWhere() {
        return lastOomWhere;
    }

    /** Current heap figures; also updates the level and runs releasers when it gets critical. */
    public Status poll() {
        MemoryUsage heap = ManagementFactory.getMemoryMXBean().getHeapMemoryUsage();
        long max = heap.getMax() > 0 ? heap.getMax() : Runtime.getRuntime().maxMemory();
        long live = liveAfterGc;
        if (live < 0) {
            live = heap.getUsed(); // no GC info yet: be conservative
        }
        double frac = (double) live / max;
        Level newLevel;
        if (level == Level.OUT_OF_MEMORY && frac >= LOW_FRACTION) {
            newLevel = Level.OUT_OF_MEMORY; // stay red until memory has clearly recovered
        } else if (frac >= CRITICAL_FRACTION) {
            newLevel = Level.CRITICAL;
        } else if (frac >= LOW_FRACTION) {
            newLevel = Level.LOW;
        } else {
            newLevel = Level.OK;
        }
        if (newLevel != level) {
            Level old = level;
            level = newLevel;
            if (newLevel == Level.CRITICAL) {
                release();
            }
            if (newLevel.ordinal() < Level.OUT_OF_MEMORY.ordinal() && reserve == null && frac < LOW_FRACTION) {
                tryRestoreReserve();
            }
            notifyLevel(describe(old, newLevel, live, max));
        }
        return new Status(heap.getUsed(), heap.getCommitted(), max, live, level);
    }

    /**
     * Handles an OutOfMemoryError caught anywhere. Safe to call from any thread; never throws.
     *
     * @param where short description of what was being done, for the user
     */
    public void outOfMemory(OutOfMemoryError e, String where) {
        reserve = null; // first: give the rest of this method and the UI room to run
        oomCount.incrementAndGet();
        lastOomWhere = where;
        level = Level.OUT_OF_MEMORY;
        release();
        try {
            System.err.println("OutOfMemoryError during " + where + ": " + e.getMessage());
            long maxMb = Runtime.getRuntime().maxMemory() >> 20;
            notifyLevel("Out of memory during " + where + " (heap limit " + maxMb + " MB). "
                    + "Caches were cleared and live 3D was turned off. "
                    + "Raise the limit by starting with JAVA_OPTS=\"-Xmx…\" set if this keeps happening.");
        } catch (Throwable _) {
            // nothing more we can safely do
        }
    }

    /** True if the throwable (or one of its causes) is an OutOfMemoryError; handles it if so. */
    public boolean handleIfOom(Throwable t, String where) {
        for (Throwable c = t; c != null; c = c.getCause()) {
            if (c instanceof OutOfMemoryError oom) {
                outOfMemory(oom, where);
                return true;
            }
        }
        return false;
    }

    /** Installs a default handler so an OOM on any thread (including the EDT) is handled, not fatal. */
    public void installUncaughtHandler() {
        Thread.UncaughtExceptionHandler previous = Thread.getDefaultUncaughtExceptionHandler();
        Thread.setDefaultUncaughtExceptionHandler((thread, ex) -> {
            if (handleIfOom(ex, "thread \"" + thread.getName() + "\"")) {
                return;
            }
            if (previous != null) {
                previous.uncaughtException(thread, ex);
            } else {
                ex.printStackTrace();
            }
        });
    }

    private void release() {
        for (Runnable r : releasers) {
            try {
                r.run();
            } catch (Throwable _) {
                // a failing releaser must not stop the others
            }
        }
    }

    private void tryRestoreReserve() {
        try {
            reserve = new byte[RESERVE_BYTES];
        } catch (OutOfMemoryError _) {
            reserve = null;
        }
    }

    private void notifyLevel(String message) {
        for (Consumer<String> l : levelListeners) {
            try {
                l.accept(message);
            } catch (Throwable _) {
                // listener problems must not break memory handling
            }
        }
    }

    private static String describe(Level old, Level now, long live, long max) {
        String fig = String.format("%s of %s in use after GC", formatBytes(live), formatBytes(max));
        return switch (now) {
            case OK -> old == Level.OUT_OF_MEMORY ? "Memory recovered (" + fig + ")." : "Memory OK (" + fig + ").";
            case LOW -> "Memory is getting low: " + fig + ".";
            case CRITICAL -> "Memory critically low: " + fig + ". Cleared frame history and caches.";
            case OUT_OF_MEMORY -> "Out of memory (" + fig + ").";
        };
    }

    public static String formatBytes(long b) {
        if (b >= 1L << 30) {
            return String.format("%.1f GB", b / (double) (1L << 30));
        }
        if (b >= 1L << 20) {
            return String.format("%.0f MB", b / (double) (1L << 20));
        }
        return String.format("%d KB", b >> 10);
    }
}
