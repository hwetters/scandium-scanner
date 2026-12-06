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
import java.io.Reader;
import java.io.Writer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;

/**
 * Settings that belong to one physical scanner, chiefly its calibration. Stored as a small
 * properties file per scanner in ~/.config/scandium/profiles, named by the scanner's stable USB id
 * (vendor-product-serial). A new scanner gets a profile from the template of its model.
 */
public final class ScannerProfile {

    /** Known scanner models: USB ids, a display name and the starting calibration. */
    public record Model(String vendorId, String productId, String name, CameraModel defaults) {
        boolean matches(String vendor, String product) {
            return vendorId.equalsIgnoreCase(vendor) && productId.equalsIgnoreCase(product);
        }
    }

    /**
     * Model templates. Add an entry here for another scanner model (its stream formats may also
     * need support in ScannerSession).
     */
    public static final List<Model> MODELS = List.of(
            new Model("2207", "110c", "Revopoint MINI", CameraModel.revopointMiniCalibrated()));

    public final String id;
    public String name;
    public String model;
    public String vendorId;
    public String productId;
    public String serial;
    public final CameraModel camera;
    /** Set for profiles created from a template: the calibration was measured on another unit. */
    public boolean fromTemplate;

    private ScannerProfile(String id, CameraModel camera) {
        this.id = id;
        this.camera = camera;
    }

    /** A copy of a profile with the given calibration (e.g. to store with a recording). */
    public static ScannerProfile copyOf(ScannerProfile p, CameraModel cam) {
        ScannerProfile c = fromProperties(p.id, p.toProperties());
        c.camera.setFrom(cam);
        return c;
    }

    public static Path directory() {
        String xdg = System.getenv("XDG_CONFIG_HOME");
        Path base = xdg != null && !xdg.isBlank() ? Path.of(xdg) : Path.of(System.getProperty("user.home"), ".config");
        return base.resolve("scandium").resolve("profiles");
    }

    /** Profile for a connected scanner: loaded if it exists, otherwise created from its model's template. */
    public static ScannerProfile forScanner(DeviceFinder.Scanner s) {
        ScannerProfile p = load(s.id());
        if (p != null) {
            return p;
        }
        DeviceFinder.UsbInfo u = s.usb();
        Model m = MODELS.stream().filter(x -> x.matches(u.vendorId(), u.productId())).findFirst().orElse(null);
        CameraModel cam = m != null ? m.defaults().copy() : new CameraModel();
        p = new ScannerProfile(s.id(), cam);
        p.model = m != null ? m.name() : u.manufacturer() + " " + u.product();
        p.name = p.model + " " + (u.serial().length() > 6 ? u.serial().substring(u.serial().length() - 6) : u.serial());
        p.vendorId = u.vendorId();
        p.productId = u.productId();
        p.serial = u.serial();
        p.fromTemplate = m != null;
        return p;
    }

    /** All saved profiles (also of scanners that are not connected). */
    public static List<ScannerProfile> all() {
        var out = new ArrayList<ScannerProfile>();
        Path dir = directory();
        if (!Files.isDirectory(dir)) {
            return out;
        }
        try (var files = Files.list(dir)) {
            for (Path f : files.filter(x -> x.toString().endsWith(".properties")).sorted().toList()) {
                ScannerProfile p = load(f.getFileName().toString().replaceFirst("\\.properties$", ""));
                if (p != null) {
                    out.add(p);
                }
            }
        } catch (IOException _) {
            // nothing saved yet
        }
        return out;
    }

    public static ScannerProfile load(String id) {
        Path f = directory().resolve(id + ".properties");
        if (!Files.exists(f)) {
            return null;
        }
        var pr = new Properties();
        try (Reader r = Files.newBufferedReader(f)) {
            pr.load(r);
        } catch (IOException _) {
            return null;
        }
        return fromProperties(id, pr);
    }

    static ScannerProfile fromProperties(String id, Properties pr) {
        var c = new CameraModel();
        c.fx = d(pr, "camera.fx", c.fx);
        c.fy = d(pr, "camera.fy", c.fy);
        c.cx = d(pr, "camera.cx", c.cx);
        c.cy = d(pr, "camera.cy", c.cy);
        c.scale = d(pr, "camera.scale", c.scale);
        c.offset = d(pr, "camera.offset", c.offset);
        c.calibrated = Boolean.parseBoolean(pr.getProperty("camera.calibrated", "false"));
        var p = new ScannerProfile(id, c);
        p.name = pr.getProperty("name", id);
        p.model = pr.getProperty("model", "");
        p.vendorId = pr.getProperty("usb.vendor", "");
        p.productId = pr.getProperty("usb.product", "");
        p.serial = pr.getProperty("usb.serial", "");
        p.fromTemplate = Boolean.parseBoolean(pr.getProperty("camera.fromTemplate", "false"));
        return p;
    }

    Properties toProperties() {
        var pr = new Properties();
        pr.setProperty("name", name);
        pr.setProperty("model", model);
        pr.setProperty("usb.vendor", vendorId);
        pr.setProperty("usb.product", productId);
        pr.setProperty("usb.serial", serial);
        pr.setProperty("camera.fx", fmt(camera.fx));
        pr.setProperty("camera.fy", fmt(camera.fy));
        pr.setProperty("camera.cx", fmt(camera.cx));
        pr.setProperty("camera.cy", fmt(camera.cy));
        pr.setProperty("camera.scale", fmt(camera.scale));
        pr.setProperty("camera.offset", fmt(camera.offset));
        pr.setProperty("camera.calibrated", String.valueOf(camera.calibrated));
        pr.setProperty("camera.fromTemplate", String.valueOf(fromTemplate));
        return pr;
    }

    public void save() throws IOException {
        Files.createDirectories(directory());
        writeTo(directory().resolve(id + ".properties"));
    }

    /** Writes this profile (identity and calibration) to a file, e.g. next to a recording. */
    public void writeTo(Path file) throws IOException {
        try (Writer w = Files.newBufferedWriter(file)) {
            toProperties().store(w, "Scandium Scanner scanner profile: " + name);
        }
    }

    /** Reads a profile written by {@link #writeTo}, or null. */
    public static ScannerProfile readFrom(Path file) {
        if (!Files.exists(file)) {
            return null;
        }
        var pr = new Properties();
        try (Reader r = Files.newBufferedReader(file)) {
            pr.load(r);
        } catch (IOException _) {
            return null;
        }
        String serial = pr.getProperty("usb.serial", "");
        String id = (pr.getProperty("usb.vendor", "x") + "-" + pr.getProperty("usb.product", "x") + "-"
                + (serial.isBlank() ? "noserial" : serial)).replaceAll("[^A-Za-z0-9._-]", "_");
        return fromProperties(id, pr);
    }

    private static double d(Properties pr, String key, double def) {
        try {
            return Double.parseDouble(pr.getProperty(key, String.valueOf(def)));
        } catch (NumberFormatException _) {
            return def;
        }
    }

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.9g", v);
    }

    @Override
    public String toString() {
        return name;
    }
}
