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
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Runs the scanner's streams and copes with its firmware quirks, observed on a MINI (2207:110c):
 * <ul>
 *   <li>/dev/videoN "DepthCam" delivers a depth map when opened as GRAY16 640x400 and the stereo
 *       IR pair (two 8-bit 640x400 images stacked vertically) when opened as YUYV 640x400.</li>
 *   <li>Whenever a stream is closed the whole USB device re-enumerates (~1 s), which also kills the
 *       RGB stream. A mode switch is therefore: stop all, wait for the device to return, restart.</li>
 *   <li>Frames right around a reset can carry the other mode's content, so frames are classified
 *       and mismatches are dropped.</li>
 * </ul>
 */
public final class ScannerSession implements AutoCloseable {

    public enum Mode { DEPTH, IR }

    public static final int W = 640;
    public static final int H = 400;
    public static final int RGB_W = 1280;
    public static final int RGB_H = 800;

    public interface Listener {
        /** A depth frame and the moment it was received from the scanner (System.nanoTime clock). */
        void depth(DepthFrame frame, long nanos);

        /** Stereo IR as raw bytes: 640x800, top half and bottom half are the two cameras. */
        void ir(byte[] stacked);

        void rgb(java.awt.image.BufferedImage image);

        void status(String message);
    }

    private final Listener listener;
    /** Id of the scanner to stream from (see DeviceFinder.Scanner); null = the first one found. */
    private volatile String targetId;
    private Mode mode = Mode.DEPTH;
    private boolean rgbEnabled = true;
    private volatile boolean running;
    /** Running capture sources: direct V4L2 grabbers, or ffmpeg ones as a fallback. */
    private AutoCloseable depthGrabber;
    private AutoCloseable rgbGrabber;
    private static final java.lang.foreign.ValueLayout.OfShort LE_SHORT =
            java.lang.foreign.ValueLayout.JAVA_SHORT_UNALIGNED.withOrder(java.nio.ByteOrder.LITTLE_ENDIAN);
    private Thread restartThread;
    private final Object lock = new Object();
    /** Frames since the stream opened; only early frames are checked for wrong-mode content. */
    private final java.util.concurrent.atomic.AtomicInteger framesSinceOpen = new java.util.concurrent.atomic.AtomicInteger();
    private static final int GUARD_FRAMES = 30;

    public ScannerSession(Listener listener) {
        this.listener = listener;
    }

    /**
     * Chooses which connected scanner to stream from, by its stable id (vendor-product-serial), so
     * it is found again after its USB reset even if its /dev/video numbers change.
     */
    public void setScanner(String id) {
        targetId = id;
    }

    public String scanner() {
        return targetId;
    }

    public boolean isRunning() {
        return running;
    }

    public Mode mode() {
        return mode;
    }

    /** Starts (or restarts) streaming with the given configuration. Returns immediately. */
    public void start(Mode newMode, boolean withRgb) {
        synchronized (lock) {
            boolean wasStreaming = depthGrabber != null || rgbGrabber != null;
            mode = newMode;
            rgbEnabled = withRgb;
            running = true;
            stopGrabbers();
            scheduleOpen(wasStreaming);
        }
    }

    public void stop() {
        synchronized (lock) {
            running = false;
            stopGrabbers();
            if (restartThread != null) {
                restartThread.interrupt();
            }
        }
        listener.status("Stopped");
    }

    @Override
    public void close() {
        stop();
    }

    private void stopGrabbers() {
        closeQuietly(depthGrabber);
        closeQuietly(rgbGrabber);
        depthGrabber = null;
        rgbGrabber = null;
    }

    /** Opens the streams on a background thread, first waiting out a device reset if one is expected. */
    private void scheduleOpen(boolean expectReset) {
        if (restartThread != null) {
            restartThread.interrupt();
        }
        var t = new Thread(() -> openWhenReady(expectReset), "scanner-open");
        t.setDaemon(true);
        restartThread = t;
        t.start();
    }

    private void openWhenReady(boolean expectReset) {
        try {
            if (expectReset) {
                listener.status("Waiting for scanner to reset…");
                waitForReset();
            }
            for (int attempt = 0; running && !Thread.currentThread().isInterrupted(); attempt++) {
                var scanner = DeviceFinder.findScanner(targetId);
                var depthNode = scanner == null ? null : scanner.depth();
                var rgbNode = scanner == null ? null : scanner.rgb();
                if (depthNode != null && isOpenable(depthNode.device())
                        && (!rgbEnabled || (rgbNode != null && isOpenable(rgbNode.device())))) {
                    Thread.sleep(300); // let the firmware settle after enumeration
                    synchronized (lock) {
                        if (!running || Thread.currentThread() != restartThread) {
                            return;
                        }
                        openGrabbers(depthNode.device(), rgbEnabled ? rgbNode.device() : null);
                    }
                    return;
                }
                if (attempt == 0) {
                    listener.status("Waiting for scanner…");
                } else if (attempt % 15 == 0) {
                    listener.status("Still waiting for scanner (is it plugged in?)…");
                }
                Thread.sleep(300);
            }
        } catch (InterruptedException _) {
            Thread.currentThread().interrupt(); // superseded by a newer start/stop
        }
    }

    /** After a stream closes the device drops off the bus; wait for that so we don't open a dying node. */
    private void waitForReset() throws InterruptedException {
        long deadline = System.currentTimeMillis() + 3000;
        while (System.currentTimeMillis() < deadline) {
            if (DeviceFinder.findScanner(targetId) == null) {
                return; // gone; caller then waits for it to come back
            }
            Thread.sleep(100);
        }
    }

    private static boolean isOpenable(String dev) {
        Path p = Path.of(dev);
        return Files.isReadable(p) && Files.isWritable(p);
    }

    private static void closeQuietly(AutoCloseable c) {
        if (c != null) {
            try {
                c.close();
            } catch (Exception _) {
                // stopping anyway
            }
        }
    }

    /**
     * Opens the streams: directly through V4L2 (no extra process, frames read from kernel buffers),
     * falling back to ffmpeg if that is not possible. Depth is opened first: the scanner's colour
     * camera only delivers frames while the depth stream runs.
     */
    private void openGrabbers(String depthDev, String rgbDev) {
        Mode m = mode;
        framesSinceOpen.set(0);
        String backend;
        try {
            var d = new scandium.v4l2.V4l2Grabber(depthDev, W, H,
                    m == Mode.DEPTH ? scandium.v4l2.V4l2Device.FMT_Y16 : scandium.v4l2.V4l2Device.FMT_YUYV,
                    m == Mode.DEPTH ? this::onDepthData : this::onIrData, listener::status);
            depthGrabber = d; // stored before starting: stopGrabbers() then closes it if anything fails
            d.setOnEnd(this::onStreamLost);
            d.start();
            if (rgbDev != null) {
                var r = new scandium.v4l2.V4l2Grabber(rgbDev, RGB_W, RGB_H, scandium.v4l2.V4l2Device.FMT_MJPEG,
                        this::onRgbJpeg, listener::status);
                rgbGrabber = r;
                r.setOnEnd(this::onStreamLost);
                r.start();
            }
            backend = "direct V4L2";
        } catch (IOException | RuntimeException | LinkageError e) {
            stopGrabbers();
            try {
                openFfmpeg(m, depthDev, rgbDev);
                backend = "ffmpeg, since direct capture failed: " + e.getMessage();
            } catch (IOException e2) {
                stopGrabbers();
                listener.status("Could not start the scanner streams: " + e2.getMessage());
                running = false;
                return;
            }
        }
        listener.status("Streaming " + (m == Mode.DEPTH ? "depth" : "stereo IR") + " from " + depthDev
                + (rgbDev != null ? " + RGB from " + rgbDev : "") + " (" + backend + ")");
    }

    private void openFfmpeg(Mode m, String depthDev, String rgbDev) throws IOException {
        FfmpegGrabber d = m == Mode.DEPTH
                ? new FfmpegGrabber(depthDev, "gray16le", W, H, "gray16le", W * H * 2,
                        b -> onDepthData(java.lang.foreign.MemorySegment.ofArray(b), System.nanoTime()), listener::status)
                : new FfmpegGrabber(depthDev, "yuyv422", W, H, "yuyv422", W * H * 2,
                        b -> onIrData(java.lang.foreign.MemorySegment.ofArray(b), System.nanoTime()), listener::status);
        depthGrabber = d; // stored before starting, as above
        d.setOnEnd(this::onStreamLost);
        d.start();
        if (rgbDev != null) {
            FfmpegGrabber r = new FfmpegGrabber(rgbDev, "mjpeg", RGB_W, RGB_H, "rgb24", RGB_W * RGB_H * 3,
                    b -> listener.rgb(Colormap.rgbImage(b, RGB_W, RGB_H)), listener::status);
            rgbGrabber = r;
            r.setOnEnd(this::onStreamLost);
            r.start();
        }
    }

    private void onStreamLost() {
        synchronized (lock) {
            if (!running) {
                return;
            }
            listener.status("Stream lost, reconnecting…");
            stopGrabbers();
            scheduleOpen(true);
        }
    }

    /** Depth frame from the capture: 16-bit little-endian pixels, bulk-copied out of the kernel buffer. */
    private void onDepthData(java.lang.foreign.MemorySegment seg, long nanos) {
        if (seg.byteSize() < (long) W * H * 2) {
            return;
        }
        if (framesSinceOpen.getAndIncrement() < GUARD_FRAMES && looksLikeIr(seg)) {
            return;
        }
        var s = new short[W * H];
        java.lang.foreign.MemorySegment.copy(seg, LE_SHORT, 0, s, 0, s.length);
        var raw = new float[s.length];
        for (int i = 0; i < s.length; i++) {
            raw[i] = s[i] & 0xffff;
        }
        listener.depth(new DepthFrame(W, H, raw), nanos);
    }

    private void onIrData(java.lang.foreign.MemorySegment seg, long nanos) {
        if (seg.byteSize() < (long) W * H * 2) {
            return;
        }
        if (framesSinceOpen.getAndIncrement() < GUARD_FRAMES && !looksLikeIr(seg)) {
            return;
        }
        listener.ir(seg.asSlice(0, (long) W * H * 2).toArray(java.lang.foreign.ValueLayout.JAVA_BYTE));
    }

    /** Color frame: the camera's JPEG (it includes its Huffman tables) decoded straight to an image. */
    private void onRgbJpeg(java.lang.foreign.MemorySegment seg, long nanos) {
        byte[] jpeg = seg.toArray(java.lang.foreign.ValueLayout.JAVA_BYTE);
        try {
            var img = javax.imageio.ImageIO.read(new java.io.ByteArrayInputStream(jpeg));
            if (img != null) {
                listener.rgb(img);
            }
        } catch (IOException _) {
            // a corrupt frame now and then is normal for USB cameras: skip it
        }
    }

    /**
     * IR frames have almost no zero bytes; depth maps have many (invalid pixels are 0x0000, and in
     * valid pixels the high byte is rarely zero but the scene almost never fills the whole frame).
     * As a second cue, IR images have the top and bottom halves closely correlated.
     */
    static boolean looksLikeIr(byte[] b) {
        return looksLikeIr(java.lang.foreign.MemorySegment.ofArray(b));
    }

    static boolean looksLikeIr(java.lang.foreign.MemorySegment b) {
        long len = b.byteSize();
        int zeros = 0;
        for (long i = 0; i < len; i += 7) {
            if (b.get(java.lang.foreign.ValueLayout.JAVA_BYTE, i) == 0) {
                zeros++;
            }
        }
        double zeroFrac = zeros / (len / 7.0);
        if (zeroFrac > 0.05) {
            return false;
        }
        // Few zeros: either IR, or a depth map of a scene that fills the frame. Depth pixels are
        // little-endian 16-bit, so even and odd bytes have very different statistics; IR bytes don't.
        long even = 0;
        long odd = 0;
        for (long i = 0; i + 1 < len; i += 2) {
            even += b.get(java.lang.foreign.ValueLayout.JAVA_BYTE, i) & 0xff;
            odd += b.get(java.lang.foreign.ValueLayout.JAVA_BYTE, i + 1) & 0xff;
        }
        double ratio = (even + 1.0) / (odd + 1.0);
        return ratio > 0.8 && ratio < 1.25;
    }
}
