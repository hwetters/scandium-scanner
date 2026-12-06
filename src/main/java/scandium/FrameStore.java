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

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.channels.FileChannel;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.AbstractList;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Recorded depth frames, kept in memory as raw 16-bit values (half the size of float frames).
 * When memory runs low the store switches to "spill" mode: new frames go to a temporary spool file
 * on disk, and {@link #spillAll()} moves frames already in memory there too. Readers see one list
 * either way. The spool lives in ~/.cache/scandium (not /tmp, which is often RAM-backed) and is
 * deleted on {@link #clear()} and at exit.
 */
public final class FrameStore {

    public static final int W = 640;
    public static final int H = 400;
    private static final int FRAME_BYTES = W * H * 2;

    private final List<short[]> memory = new ArrayList<>(); // null when the frame is on disk
    private final List<Long> offsets = new ArrayList<>();   // spool offset, or -1
    private Path spoolFile;
    private FileChannel spool;
    private long spoolEnd;
    private int inMemory;
    private int onDisk;
    private volatile boolean spillMode;

    public synchronized int size() {
        return memory.size();
    }

    public synchronized int inMemoryCount() {
        return inMemory;
    }

    public synchronized int onDiskCount() {
        return onDisk;
    }

    public synchronized long memoryBytes() {
        return (long) inMemory * FRAME_BYTES;
    }

    public synchronized long diskBytes() {
        return (long) onDisk * FRAME_BYTES;
    }

    public Path spoolFile() {
        return spoolFile;
    }

    public boolean isSpilling() {
        return spillMode;
    }

    /** From now on, store new frames on disk (memory is getting low). */
    public void setSpillMode(boolean on) {
        spillMode = on;
    }

    public synchronized void add(DepthFrame f) throws IOException {
        short[] raw = toRaw(f);
        if (spillMode) {
            memory.add(null);
            offsets.add(writeToSpool(raw));
            onDisk++;
        } else {
            memory.add(raw);
            offsets.add(-1L);
            inMemory++;
        }
    }

    /** Moves every in-memory frame to the spool file, freeing its memory. */
    public synchronized void spillAll() throws IOException {
        spillMode = true;
        for (int i = 0; i < memory.size(); i++) {
            short[] raw = memory.get(i);
            if (raw != null) {
                offsets.set(i, writeToSpool(raw));
                memory.set(i, null);
                inMemory--;
                onDisk++;
            }
        }
    }

    public synchronized DepthFrame get(int i) {
        short[] raw = memory.get(i);
        if (raw == null) {
            raw = readFromSpool(offsets.get(i));
        }
        return fromRaw(raw);
    }

    /** Raw values of frame i (for saving), without converting to millimeters. */
    public synchronized short[] raw(int i) {
        short[] raw = memory.get(i);
        return raw != null ? raw.clone() : readFromSpool(offsets.get(i));
    }

    /** Read-only list view; frames on disk are read on access. */
    public List<DepthFrame> asList() {
        return new AbstractList<>() {
            @Override
            public DepthFrame get(int index) {
                return FrameStore.this.get(index);
            }

            @Override
            public int size() {
                return FrameStore.this.size();
            }
        };
    }

    /** Drops all frames and deletes the spool file. Spill mode is reset. */
    public synchronized void clear() {
        memory.clear();
        offsets.clear();
        inMemory = 0;
        onDisk = 0;
        spillMode = false;
        closeSpool();
    }

    /** Short human-readable state, e.g. for the status bar; empty when the store is empty. */
    public synchronized String summary() {
        if (memory.isEmpty()) {
            return "";
        }
        if (onDisk == 0) {
            return String.format(Locale.ROOT, "Scan: %d frames in memory (%s)", inMemory,
                    MemoryGuard.formatBytes(memoryBytes()));
        }
        return String.format(Locale.ROOT, "Scan: %d in memory, %d spooled to disk (%s)", inMemory, onDisk,
                MemoryGuard.formatBytes(diskBytes()));
    }

    // ------------------------------------------------------------------ spool file

    private long writeToSpool(short[] raw) throws IOException {
        if (spool == null) {
            Path dir = Path.of(System.getProperty("user.home"), ".cache", "scandium");
            Files.createDirectories(dir);
            spoolFile = Files.createTempFile(dir, "frames-", ".spool");
            spoolFile.toFile().deleteOnExit();
            spool = FileChannel.open(spoolFile, StandardOpenOption.READ, StandardOpenOption.WRITE);
            spoolEnd = 0;
        }
        var bb = ByteBuffer.allocate(FRAME_BYTES).order(ByteOrder.LITTLE_ENDIAN);
        bb.asShortBuffer().put(raw);
        long at = spoolEnd;
        long pos = at;
        while (bb.hasRemaining()) {
            pos += spool.write(bb, pos);
        }
        spoolEnd = pos;
        return at;
    }

    private short[] readFromSpool(long offset) {
        try {
            var bb = ByteBuffer.allocate(FRAME_BYTES).order(ByteOrder.LITTLE_ENDIAN);
            long pos = offset;
            while (bb.hasRemaining()) {
                int n = spool.read(bb, pos);
                if (n < 0) {
                    throw new IOException("spool file truncated");
                }
                pos += n;
            }
            bb.flip();
            var raw = new short[W * H];
            bb.asShortBuffer().get(raw);
            return raw;
        } catch (IOException e) {
            throw new IllegalStateException("Could not read a spooled frame: " + e.getMessage(), e);
        }
    }

    private void closeSpool() {
        if (spool != null) {
            try {
                spool.close();
            } catch (IOException _) {
                // best effort
            }
            spool = null;
        }
        if (spoolFile != null) {
            try {
                Files.deleteIfExists(spoolFile);
            } catch (IOException _) {
                // deleteOnExit will retry
            }
            spoolFile = null;
        }
    }

    // ------------------------------------------------------------------ conversion

    static short[] toRaw(DepthFrame f) {
        float[] r = f.raw();
        var s = new short[r.length];
        for (int i = 0; i < r.length; i++) {
            s[i] = (short) Math.round(r[i]);
        }
        return s;
    }

    static DepthFrame fromRaw(short[] s) {
        var r = new float[s.length];
        for (int i = 0; i < s.length; i++) {
            r[i] = s[i] & 0xffff;
        }
        return new DepthFrame(W, H, r);
    }
}
