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
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * Reads fixed-size raw frames from a V4L2 device by running ffmpeg as a subprocess.
 * Java has no V4L2 API, and ffmpeg is a dependable, already-installed way to get frames.
 */
public final class FfmpegGrabber implements AutoCloseable {

    private final List<String> command;
    private final int frameBytes;
    private final Consumer<byte[]> sink;
    private final Consumer<String> onError;
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile Runnable onEnd = () -> { };
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile Process process;
    private Thread reader;

    /**
     * @param device      e.g. /dev/video0
     * @param inputFormat v4l2 input format (gray16le, yuyv422, mjpeg)
     * @param width       capture width
     * @param height      capture height
     * @param outPixFmt   ffmpeg output pixel format written to stdout
     * @param frameBytes  number of bytes per output frame
     */
    public FfmpegGrabber(String device, String inputFormat, int width, int height,
                         String outPixFmt, int frameBytes,
                         Consumer<byte[]> sink, Consumer<String> onError) {
        this.command = new ArrayList<>(List.of(
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
                "-f", "v4l2", "-input_format", inputFormat,
                "-video_size", width + "x" + height,
                "-i", device,
                "-f", "rawvideo", "-pix_fmt", outPixFmt, "-"));
        this.frameBytes = frameBytes;
        this.sink = sink;
        this.onError = onError;
    }

    public synchronized void start() throws IOException {
        if (process != null) {
            return;
        }
        var pb = new ProcessBuilder(command);
        Process p = pb.start();
        process = p;
        var errDrain = new Thread(() -> drainStderr(p), "ffmpeg-stderr");
        errDrain.setDaemon(true);
        errDrain.start();
        reader = new Thread(() -> readLoop(p), "ffmpeg-reader");
        reader.setDaemon(true);
        reader.start();
    }

    private void readLoop(Process p) {
        try (InputStream in = p.getInputStream()) {
            while (true) {
                byte[] frame;
                try {
                    // allocate before reading, so running out of memory never loses stream bytes
                    frame = new byte[frameBytes];
                } catch (OutOfMemoryError e) {
                    MemoryGuard.get().outOfMemory(e, "receiving a frame");
                    in.skipNBytes(frameBytes); // drop this frame, stay aligned
                    continue;
                }
                if (in.readNBytes(frame, 0, frameBytes) < frameBytes) {
                    break;
                }
                try {
                    sink.accept(frame);
                } catch (OutOfMemoryError e) {
                    MemoryGuard.get().outOfMemory(e, "processing a frame");
                }
            }
        } catch (IOException e) {
            if (process == p) {
                onError.accept("Read error: " + e.getMessage());
            }
        } catch (RuntimeException e) {
            onError.accept("Frame processing error: " + e);
        }
        if (process == p) {
            // stream ended without close(): device vanished or ffmpeg failed
            process = null;
            onEnd.run();
        }
    }

    /** Called (on the reader thread) when the stream ends without close() being called. */
    public void setOnEnd(Runnable onEnd) {
        this.onEnd = onEnd;
    }

    private void drainStderr(Process p) {
        try (InputStream err = p.getErrorStream()) {
            String text = new String(err.readAllBytes()).trim();
            if (!text.isEmpty() && process == p) {
                onError.accept("ffmpeg: " + text);
            }
        } catch (IOException _) {
            // process went away
        }
    }

    @Override
    public synchronized void close() {
        Process p = process;
        process = null;
        if (p != null) {
            p.destroy();
            try {
                if (!p.waitFor(2, java.util.concurrent.TimeUnit.SECONDS)) {
                    p.destroyForcibly();
                }
            } catch (InterruptedException _) {
                Thread.currentThread().interrupt();
                p.destroyForcibly();
            }
        }
    }
}
