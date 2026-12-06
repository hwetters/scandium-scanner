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
package scandium.v4l2;

import java.io.IOException;
import java.lang.foreign.MemorySegment;
import java.util.function.Consumer;

/**
 * Runs a {@link V4l2Device} on its own thread and hands every frame to a sink, straight from the
 * kernel buffer (no copy; the segment is only valid during the call).
 *
 * <p>The time passed with a frame is when it was taken from the driver, i.e. when its transfer
 * completed. For this scanner that is the meaningful moment: the kernel's own timestamp marks the
 * start of a transfer, and the scanner starts sending the first frame of each depth pair long before
 * it is complete (measured: transfers of paired frames start 374 ms apart but complete 63 ms apart,
 * and both show the same instant).
 */
public final class V4l2Grabber implements AutoCloseable {

    /** Receives a frame: its bytes (valid only during the call) and its completion time (System.nanoTime). */
    public interface Sink {
        void frame(MemorySegment data, long nanos);
    }

    private final String device;
    private final int width;
    private final int height;
    private final int fourcc;
    private final Sink sink;
    private final Consumer<String> onError;
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile Runnable onEnd = () -> { };
    private volatile boolean running;
    private Thread thread;
    private V4l2Device dev;

    public V4l2Grabber(String device, int width, int height, int fourcc, Sink sink, Consumer<String> onError) {
        this.device = device;
        this.width = width;
        this.height = height;
        this.fourcc = fourcc;
        this.sink = sink;
        this.onError = onError;
    }

    /** Called (on the capture thread) when the stream ends without close(), e.g. the device reset. */
    public void setOnEnd(Runnable r) {
        onEnd = r;
    }

    /** Opens the device and starts capturing; throws if the device or format is unavailable. */
    public synchronized void start() throws IOException {
        if (running) {
            return;
        }
        dev = V4l2Device.open(device, width, height, fourcc, 4);
        running = true;
        V4l2Device d = dev;
        thread = new Thread(() -> loop(d), "v4l2-" + device.substring(device.lastIndexOf('/') + 1));
        thread.setDaemon(true);
        thread.setPriority(Thread.MAX_PRIORITY - 1);
        thread.start();
    }

    private void loop(V4l2Device d) {
        boolean lost = false;
        try {
            while (running) {
                V4l2Device.Frame f = d.next(200);
                if (f == null) {
                    continue;
                }
                long nanos = System.nanoTime();
                try {
                    if (!f.error() && f.data().byteSize() > 0) {
                        sink.frame(f.data(), nanos);
                    }
                } catch (OutOfMemoryError e) {
                    scandium.MemoryGuard.get().outOfMemory(e, "processing a frame");
                } catch (RuntimeException e) {
                    onError.accept("Frame processing error: " + e);
                } finally {
                    d.release(f);
                }
            }
        } catch (IOException _) {
            if (running) {
                lost = true;
            }
        } finally {
            if (lost) {
                running = false;
                d.close();
                onEnd.run();
            }
        }
    }

    @Override
    public void close() {
        Thread t;
        V4l2Device d;
        synchronized (this) {
            running = false;
            t = thread;
            d = dev;
            thread = null;
            dev = null;
        }
        if (t != null) {
            try {
                t.join(1000);
            } catch (InterruptedException _) {
                Thread.currentThread().interrupt();
            }
        }
        if (d != null) {
            d.close();
        }
    }
}
