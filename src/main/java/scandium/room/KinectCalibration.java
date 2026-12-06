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

import java.io.IOException;
import java.io.Reader;
import java.io.Writer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;
import java.util.Properties;

/**
 * Camera model of a Kinect's colour camera (libfreenect's registered depth uses the same pixel
 * grid): pinhole focal lengths and centre plus two radial distortion terms, in OpenCV's convention
 * (distorted = undistorted * (1 + k1 r^2 + k2 r^4), r measured in normalised coordinates).
 *
 * <p>Stored per Kinect (by USB serial number) next to the scanner profiles, as
 * 045e-02ae-&lt;serial&gt;.properties.
 */
public record KinectCalibration(double fx, double fy, double cx, double cy, double k1, double k2,
                                boolean calibrated, String source) {

    /** Typical values for a Kinect for Xbox 360, used until a unit is calibrated. */
    public static KinectCalibration typical() {
        return new KinectCalibration(525, 525, 319.5, 239.5, 0, 0, false, "typical Kinect values");
    }

    public boolean hasDistortion() {
        return k1 != 0 || k2 != 0;
    }

    /** Distorts normalised coordinates (x, y) in place: returns the distortion factor. */
    public double factor(double x, double y) {
        double r2 = x * x + y * y;
        return 1 + k1 * r2 + k2 * r2 * r2;
    }

    public static Path file(String serial) {
        return scandium.ScannerProfile.directory().resolve("045e-02ae-" + serial.replaceAll("[^A-Za-z0-9._-]", "_")
                + ".properties");
    }

    /**
     * The calibration stored for a Kinect, or the typical values. Without a serial number (no Kinect
     * connected) the only stored Kinect calibration is used, if there is exactly one.
     */
    public static KinectCalibration load(String serial) {
        if (serial == null) {
            try (var files = Files.list(scandium.ScannerProfile.directory())) {
                var all = files.filter(f -> f.getFileName().toString().startsWith("045e-02ae-")).toList();
                if (all.size() != 1) {
                    return typical();
                }
                serial = all.getFirst().getFileName().toString().replaceFirst("^045e-02ae-", "")
                        .replaceFirst("\\.properties$", "");
            } catch (IOException _) {
                return typical();
            }
        }
        Path f = file(serial);
        if (!Files.exists(f)) {
            return typical();
        }
        Properties p = new Properties();
        try (Reader r = Files.newBufferedReader(f)) {
            p.load(r);
            return fromProperties(p, "calibration of Kinect " + serial);
        } catch (IOException | RuntimeException _) {
            return typical();
        }
    }

    public void save(String serial) throws IOException {
        Files.createDirectories(file(serial).getParent());
        Properties p = new Properties();
        p.setProperty("name", "Kinect for Xbox 360 " + serial);
        p.setProperty("model", "Kinect for Xbox 360 (1414)");
        p.setProperty("usb.vendor", "045e");
        p.setProperty("usb.product", "02ae");
        p.setProperty("usb.serial", serial);
        put(p);
        p.setProperty("source", source);
        try (Writer w = Files.newBufferedWriter(file(serial))) {
            p.store(w, "Scandium Scanner Kinect calibration (colour camera; registered depth shares it)");
        }
    }

    /** Writes the camera fields into properties (also used for recordings). */
    public void put(Properties p) {
        p.setProperty("fx", fmt(fx));
        p.setProperty("fy", fmt(fy));
        p.setProperty("cx", fmt(cx));
        p.setProperty("cy", fmt(cy));
        p.setProperty("k1", fmt(k1));
        p.setProperty("k2", fmt(k2));
        p.setProperty("calibrated", String.valueOf(calibrated));
    }

    /** Reads the camera fields; missing distortion means none (older recordings). */
    public static KinectCalibration fromProperties(Properties p, String source) {
        return new KinectCalibration(Double.parseDouble(p.getProperty("fx")), Double.parseDouble(p.getProperty("fy")),
                Double.parseDouble(p.getProperty("cx")), Double.parseDouble(p.getProperty("cy")),
                Double.parseDouble(p.getProperty("k1", "0")), Double.parseDouble(p.getProperty("k2", "0")),
                Boolean.parseBoolean(p.getProperty("calibrated", "false")), p.getProperty("source", source));
    }

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.6f", v);
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "fx %.1f fy %.1f centre %.1f,%.1f k1 %.3f k2 %.3f (%s)",
                fx, fy, cx, cy, k1, k2, source);
    }
}
