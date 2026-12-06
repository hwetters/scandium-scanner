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
package scandium.room;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.io.Reader;
import java.io.Writer;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * A recorded room sweep: registered depth (mm) and colour frames with their times, plus the camera
 * model (with lens distortion if calibrated) and the gravity direction measured at the start. Kept in memory (about 1.5 MB per frame,
 * 45 MB per second at 30 frames per second).
 *
 * <p>Saved as a folder: depth_640x480_u16le.raw, rgb_640x480_rgb24.raw, times.txt, camera.properties.
 */
public final class RoomRecording {

    public final int width;
    public final int height;
    private final List<short[]> depth = new ArrayList<>();
    private final List<byte[]> rgb = new ArrayList<>();
    private final List<Double> times = new ArrayList<>();
    /** Accelerometer readings (g, sensor axes) of the frames, null entries where unknown. */
    private final List<double[]> accel = new ArrayList<>();
    /** Camera model of the frames (may be replaced by a calibration made later). */
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile KinectCalibration camera;

    public RoomRecording(int width, int height, KinectCalibration camera) {
        this.width = width;
        this.height = height;
        this.camera = camera;
    }

    public KinectCalibration camera() {
        return camera;
    }

    /** Uses another camera model, e.g. a calibration made after the recording. */
    public void setCamera(KinectCalibration c) {
        camera = c;
    }

    public synchronized void add(short[] depthMm, byte[] rgb24, double seconds, double[] accelG) {
        depth.add(depthMm);
        rgb.add(rgb24);
        times.add(seconds);
        accel.add(accelG);
    }

    public synchronized int size() {
        return depth.size();
    }

    public synchronized short[] depth(int i) {
        return depth.get(i);
    }

    public synchronized byte[] rgb(int i) {
        return rgb.get(i);
    }

    public synchronized double time(int i) {
        return times.get(i);
    }

    public synchronized double duration() {
        return times.isEmpty() ? 0 : times.getLast();
    }

    public long bytes() {
        return (long) size() * width * height * 5;
    }

    /**
     * Up direction in the first frame's camera coordinates (x right, y down, z forward), from the
     * Kinect's accelerometer averaged over the first frames (taken while the Kinect is still held
     * steady); null if there are no readings. Sensor axes relate to the camera as up = (-ax, -ay, az),
     * measured by tilting the head with its motor against the floor plane.
     */
    public synchronized double[] upAtStart() {
        double sx = 0;
        double sy = 0;
        double sz = 0;
        int n = 0;
        for (int i = 0; i < Math.min(10, accel.size()); i++) {
            double[] a = accel.get(i);
            if (a != null) {
                sx -= a[0];
                sy -= a[1];
                sz += a[2];
                n++;
            }
        }
        double l = Math.sqrt(sx * sx + sy * sy + sz * sz);
        return n == 0 || l < 0.5 * n ? null : new double[]{sx / l, sy / l, sz / l};
    }

    public void save(Path dir) throws IOException {
        Files.createDirectories(dir);
        int n = size();
        try (OutputStream d = new BufferedOutputStream(Files.newOutputStream(dir.resolve(depthName())), 1 << 20);
             OutputStream c = new BufferedOutputStream(Files.newOutputStream(dir.resolve(rgbName())), 1 << 20)) {
            ByteBuffer bb = ByteBuffer.allocate(width * height * 2).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < n; i++) {
                bb.clear();
                bb.asShortBuffer().put(depth(i));
                d.write(bb.array());
                c.write(rgb(i));
            }
        }
        StringBuilder t = new StringBuilder();
        for (int i = 0; i < n; i++) {
            double[] a;
            synchronized (this) {
                a = accel.get(i);
            }
            t.append(String.format(Locale.ROOT, "%.6f", time(i)));
            if (a != null) {
                t.append(String.format(Locale.ROOT, " %.4f %.4f %.4f", a[0], a[1], a[2]));
            }
            t.append('\n');
        }
        Files.writeString(dir.resolve("times.txt"), t.toString());
        Properties p = new Properties();
        p.setProperty("device", "Kinect for Xbox 360 (libfreenect, depth registered to colour)");
        p.setProperty("width", String.valueOf(width));
        p.setProperty("height", String.valueOf(height));
        camera.put(p);
        try (Writer w = Files.newBufferedWriter(dir.resolve("camera.properties"))) {
            p.store(w, "Scandium Scanner room recording");
        }
    }

    private String depthName() {
        return "depth_" + width + "x" + height + "_u16le.raw";
    }

    private String rgbName() {
        return "rgb_" + width + "x" + height + "_rgb24.raw";
    }

    /** Whether a folder holds a room recording. */
    public static boolean isRecording(Path dir) {
        return Files.exists(dir.resolve("camera.properties")) && Files.exists(dir.resolve("times.txt"));
    }

    public static RoomRecording load(Path dir) throws IOException {
        Properties p = new Properties();
        try (Reader r = Files.newBufferedReader(dir.resolve("camera.properties"))) {
            p.load(r);
        }
        RoomRecording rec = new RoomRecording(Integer.parseInt(p.getProperty("width")),
                Integer.parseInt(p.getProperty("height")), KinectCalibration.fromProperties(p, "recording"));
        List<String> lines = Files.readAllLines(dir.resolve("times.txt")).stream().filter(s -> !s.isBlank()).toList();
        int px = rec.width * rec.height;
        try (var d = new BufferedInputStream(Files.newInputStream(dir.resolve(rec.depthName())), 1 << 20);
             var c = new BufferedInputStream(Files.newInputStream(dir.resolve(rec.rgbName())), 1 << 20)) {
            byte[] db = new byte[px * 2];
            for (String line : lines) {
                byte[] cb = new byte[px * 3];
                if (d.readNBytes(db, 0, db.length) != db.length || c.readNBytes(cb, 0, cb.length) != cb.length) {
                    break;
                }
                short[] s = new short[px];
                ByteBuffer.wrap(db).order(ByteOrder.LITTLE_ENDIAN).asShortBuffer().get(s);
                String[] f = line.trim().split("\\s+");
                double[] a = f.length >= 4 ? new double[]{Double.parseDouble(f[1]), Double.parseDouble(f[2]),
                        Double.parseDouble(f[3])} : null;
                rec.add(s, cb, Double.parseDouble(f[0]), a);
            }
        }
        return rec;
    }
}
