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

import java.util.prefs.Preferences;

/**
 * Depth scale and pinhole intrinsics of the depth camera.
 * Revopoint does not publish these for the MINI, so defaults are estimates and
 * the GUI offers calibration helpers. Values persist via java.util.prefs.
 */
public final class CameraModel {

    public static final double DEFAULT_SCALE = 0.0025;   // mm per raw depth unit (estimate)
    public static final double DEFAULT_F = 770;          // px, ~45 deg horizontal FOV at 640 wide (estimate)

    public double scale = DEFAULT_SCALE;
    public double fx = DEFAULT_F;
    public double fy = DEFAULT_F;
    public double cx = 320;
    public double cy = 200;
    /** Depth offset (mm) added to raw × scale. */
    public double offset = 0;
    /**
     * True when these values come from a real calibration (checkerboard), so automatic estimates
     * (focal length from turntable dots) must not override them.
     */
    public boolean calibrated = false;

    /**
     * Calibration measured for a Revopoint MINI (2026-12-05): the depth map is a rectified virtual
     * camera of the stereo pair (rotated ~14.6° from the top IR camera, hence the principal point far
     * left of centre); z (mm) = 0.0050134 · raw + 7.454. Found by matching a 7 mm checkerboard seen by
     * the calibrated top IR camera with the same board in the depth map, and checked on a separate
     * scene: board within 0.2 mm of the IR-measured plane, 20 mm cube measured 20.6 × 20.4 × 19.4 mm.
     */
    public static CameraModel revopointMiniCalibrated() {
        CameraModel m = new CameraModel();
        m.fx = 933.70;
        m.fy = 921.24;
        m.cx = 106.09;
        m.cy = 129.63;
        m.scale = 0.0050134;
        m.offset = 7.454;
        m.calibrated = true;
        return m;
    }

    private static final Preferences PREFS = Preferences.userNodeForPackage(CameraModel.class);

    public static CameraModel load() {
        var m = new CameraModel();
        m.scale = PREFS.getDouble("scale", m.scale);
        m.fx = PREFS.getDouble("fx", m.fx);
        m.fy = PREFS.getDouble("fy", m.fy);
        m.cx = PREFS.getDouble("cx", m.cx);
        m.cy = PREFS.getDouble("cy", m.cy);
        m.offset = PREFS.getDouble("offset", m.offset);
        m.calibrated = PREFS.getBoolean("calibrated", m.calibrated);
        return m;
    }

    public void save() {
        PREFS.putDouble("scale", scale);
        PREFS.putDouble("fx", fx);
        PREFS.putDouble("fy", fy);
        PREFS.putDouble("cx", cx);
        PREFS.putDouble("cy", cy);
        PREFS.putDouble("offset", offset);
        PREFS.putBoolean("calibrated", calibrated);
    }

    /** Depth in mm for a raw value (0 = invalid). */
    public double mm(double raw) {
        return raw > 0 ? raw * scale + offset : 0;
    }

    /** Copies all values from another model. */
    public void setFrom(CameraModel o) {
        scale = o.scale;
        fx = o.fx;
        fy = o.fy;
        cx = o.cx;
        cy = o.cy;
        offset = o.offset;
        calibrated = o.calibrated;
    }

    public CameraModel copy() {
        var c = new CameraModel();
        c.scale = scale;
        c.fx = fx;
        c.fy = fy;
        c.cx = cx;
        c.cy = cy;
        c.offset = offset;
        c.calibrated = calibrated;
        return c;
    }

    /** Back-projects pixel (u,v) with depth z (mm) into camera space; writes x,y,z into out. */
    public void unproject(double u, double v, double z, double[] out) {
        out[0] = (u - cx) * z / fx;
        out[1] = (v - cy) * z / fy;
        out[2] = z;
    }
}
