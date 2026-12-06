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
package scandium.recon;

/** Rigid 4x4 transforms as row-major double[16]. */
public final class Mat4 {

	/** Hidden constructor */
    private Mat4() {
    	super();
    }

    public static double[] identity() {
        var m = new double[16];
        m[0] = m[5] = m[10] = m[15] = 1;
        return m;
    }

    public static double[] mul(double[] a, double[] b) {
        var r = new double[16];
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                double s = 0;
                for (int k = 0; k < 4; k++) {
                    s += a[i * 4 + k] * b[k * 4 + j];
                }
                r[i * 4 + j] = s;
            }
        }
        return r;
    }

    /** Inverse of a rigid transform (R^T, -R^T t). */
    public static double[] inverseRigid(double[] m) {
        double[] r = identity();
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                r[i * 4 + j] = m[j * 4 + i];
            }
        }
        for (int i = 0; i < 3; i++) {
            r[i * 4 + 3] = -(r[i * 4] * m[3] + r[i * 4 + 1] * m[7] + r[i * 4 + 2] * m[11]);
        }
        return r;
    }

    /** Small-angle update [rx, ry, rz, tx, ty, tz] turned into a proper rigid transform. */
    public static double[] fromTwist(double[] x) {
        double angle = Math.sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        double[] r = angle < 1e-12 ? identity() : axisAngle(x[0] / angle, x[1] / angle, x[2] / angle, angle);
        r[3] = x[3];
        r[7] = x[4];
        r[11] = x[5];
        return r;
    }

    /** Rotation about a unit axis through the origin (Rodrigues). */
    public static double[] axisAngle(double ax, double ay, double az, double angle) {
        double c = Math.cos(angle);
        double s = Math.sin(angle);
        double t = 1 - c;
        double[] r = identity();
        r[0] = t * ax * ax + c;
        r[1] = t * ax * ay - s * az;
        r[2] = t * ax * az + s * ay;
        r[4] = t * ax * ay + s * az;
        r[5] = t * ay * ay + c;
        r[6] = t * ay * az - s * ax;
        r[8] = t * ax * az - s * ay;
        r[9] = t * ay * az + s * ax;
        r[10] = t * az * az + c;
        return r;
    }

    /**
     * Approximate fractional power of a rigid motion: rotation angle scaled by f about the same axis,
     * translation scaled by f. Good enough as a motion prediction for small steps.
     */
    public static double[] fraction(double[] m, double f) {
        double ang = angle(m);
        double[] ax = axis(m);
        double[] r = ang < 1e-12 ? identity() : axisAngle(ax[0], ax[1], ax[2], ang * f);
        r[3] = m[3] * f;
        r[7] = m[7] * f;
        r[11] = m[11] * f;
        return r;
    }

    /** Rotation angle in radians, in [0, pi]. */
    public static double angle(double[] m) {
        double c = (m[0] + m[5] + m[10] - 1) / 2;
        return Math.acos(Math.clamp(c, -1.0, 1.0));
    }

    /** Unit rotation axis (undefined direction for zero rotation). */
    public static double[] axis(double[] m) {
        double x = m[9] - m[6];
        double y = m[2] - m[8];
        double z = m[4] - m[1];
        double n = Math.sqrt(x * x + y * y + z * z);
        if (n < 1e-15) {
            return new double[]{0, 1, 0};
        }
        return new double[]{x / n, y / n, z / n};
    }

    /** Solves the symmetric positive (semi)definite system A x = b (n x n, row-major) by Gaussian elimination. */
    public static double[] solve(double[] a, double[] b, int n) {
        double[] m = a.clone();
        double[] v = b.clone();
        for (int col = 0; col < n; col++) {
            int piv = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(m[r * n + col]) > Math.abs(m[piv * n + col])) {
                    piv = r;
                }
            }
            if (Math.abs(m[piv * n + col]) < 1e-18) {
                return null;
            }
            if (piv != col) {
                for (int k = 0; k < n; k++) {
                    double t = m[col * n + k];
                    m[col * n + k] = m[piv * n + k];
                    m[piv * n + k] = t;
                }
                double t = v[col];
                v[col] = v[piv];
                v[piv] = t;
            }
            for (int r = col + 1; r < n; r++) {
                double f = m[r * n + col] / m[col * n + col];
                if (f == 0) {
                    continue;
                }
                for (int k = col; k < n; k++) {
                    m[r * n + k] -= f * m[col * n + k];
                }
                v[r] -= f * v[col];
            }
        }
        double[] x = new double[n];
        for (int r = n - 1; r >= 0; r--) {
            double s = v[r];
            for (int k = r + 1; k < n; k++) {
                s -= m[r * n + k] * x[k];
            }
            x[r] = s / m[r * n + r];
        }
        return x;
    }
}
