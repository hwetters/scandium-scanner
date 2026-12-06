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
package scandium.view;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Font;
import java.awt.FontMetrics;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.event.MouseWheelEvent;
import java.awt.image.BufferedImage;
import java.awt.image.DataBufferInt;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.stream.IntStream;

import javax.swing.JPanel;
import javax.swing.SwingUtilities;

import scandium.PointCloud;

/**
 * Interactive 3D viewer for scanned models: shaded triangle meshes and point clouds, software
 * rendered with a z-buffer on all cores.
 *
 * <ul>
 *   <li>Left-drag: orbit (turntable style, the model's up axis stays up)</li>
 *   <li>Right- or middle-drag: pan; wheel: zoom towards the cursor; double-click: fit</li>
 *   <li>Click on the surface: pick a point; two picks show their distance (mm); a third starts over</li>
 *   <li>Hover: surface coordinates (mm)</li>
 * </ul>
 */
public final class ModelViewer extends JPanel {

    private static final long serialVersionUID = 1L;

	/** Which way is up in the data. */
    public enum Up {
        /** Z up (table frame, STL/PLY exports, CAD). */
        Z,
        /** Camera frame: x right, y down, z away from the camera. */
        CAMERA
    }

    private static final Color BG_TOP = new Color(0x2b2d33);
    private static final Color BG_BOTTOM = new Color(0x17181b);
    private static final int MATERIAL = 0xc9ccd2;

    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile TriMesh mesh;
    private Up up = Up.Z;
    private String title = "";
    private float[] bounds;
    private final double[] center = new double[3];
    private double radius = 1;

    private double yaw = Math.toRadians(-30);
    private double pitch = Math.toRadians(20);
    private double zoom = 1;
    private double panX;
    private double panY;
    private boolean shading = true;

    // render state (EDT only)
    private transient BufferedImage image;
    private float[] zbuf;
    private int[] idbuf;
    private boolean dirty = true;
    private double[] lastR;
    private double lastS;
    private double lastOx;
    private double lastOy;
    private long lastRenderMs;

    // interaction
    private int pressX;
    private int pressY;
    private int lastX;
    private int lastY;
    private boolean dragged;
    private final List<double[]> picks = new ArrayList<>();
    private String hover = "";
    private String placeholder = "No model. Open an STL/PLY file, build a turntable model or start the depth stream.";

    public ModelViewer() {
        setBackground(BG_BOTTOM);
        setFocusable(true);
        var ma = new MouseAdapter() {
            @Override
            public void mousePressed(MouseEvent e) {
                pressX = lastX = e.getX();
                pressY = lastY = e.getY();
                dragged = false;
                requestFocusInWindow();
            }

            @Override
            public void mouseDragged(MouseEvent e) {
                int dx = e.getX() - lastX;
                int dy = e.getY() - lastY;
                lastX = e.getX();
                lastY = e.getY();
                if (Math.abs(e.getX() - pressX) + Math.abs(e.getY() - pressY) > 3) {
                    dragged = true;
                }
                if (SwingUtilities.isLeftMouseButton(e) && !e.isShiftDown()) {
                    yaw += dx * 0.008;
                    pitch = Math.clamp(pitch + dy * 0.008, -Math.PI / 2, Math.PI / 2);
                } else {
                    panX += dx;
                    panY += dy;
                }
                invalidateView();
            }

            @Override
            public void mouseReleased(MouseEvent e) {
                if (!dragged && SwingUtilities.isLeftMouseButton(e) && e.getClickCount() == 1) {
                    double[] p = surfacePoint(e.getX(), e.getY());
                    if (p != null) {
                        if (picks.size() >= 2) {
                            picks.clear();
                        }
                        picks.add(p);
                        repaint();
                    }
                }
            }

            @Override
            public void mouseClicked(MouseEvent e) {
                if (e.getClickCount() == 2 && SwingUtilities.isLeftMouseButton(e)) {
                    picks.clear();
                    fit();
                }
            }

            @Override
            public void mouseMoved(MouseEvent e) {
                double[] p = surfacePoint(e.getX(), e.getY());
                hover = p == null ? "" : String.format(Locale.ROOT, "x %.2f  y %.2f  z %.2f mm", p[0], p[1], p[2]);
                repaint();
            }

            @Override
            public void mouseWheelMoved(MouseWheelEvent e) {
                zoomAt(e.getX(), e.getY(), Math.pow(1.15, -e.getPreciseWheelRotation()));
            }
        };
        addMouseListener(ma);
        addMouseMotionListener(ma);
        addMouseWheelListener(ma);
    }

    // ------------------------------------------------------------------ public API

    /** Shows a mesh or point cloud. Keeps the current view unless {@code refit} is set. */
    public void setModel(TriMesh m, Up upAxis, String name, boolean refit) {
        boolean first = mesh == null;
        mesh = m;
        up = upAxis;
        title = name == null ? "" : name;
        bounds = m == null ? null : m.bounds();
        if (m != null && (first || refit)) {
            picks.clear();
            computeCenter(m);
            fitZoomOnly();
        }
        invalidateView();
    }

    /** Live/derived point cloud (camera frame unless told otherwise). */
    public void setCloud(PointCloud c) {
        setCloud(c, Up.CAMERA, "");
    }

    public void setCloud(PointCloud c, Up upAxis, String name) {
        if (c == null) {
            setModel(null, upAxis, name, false);
            return;
        }
        float[] v = c.count * 3 == c.xyz.length ? c.xyz : Arrays.copyOf(c.xyz, c.count * 3);
        int[] rgb = c.rgb.length == c.count ? c.rgb : Arrays.copyOf(c.rgb, c.count);
        float[] n = c.normals == null ? null : (c.normals.length == c.count * 3 ? c.normals : Arrays.copyOf(c.normals, c.count * 3));
        setModel(new TriMesh(v, n, rgb, null), upAxis, name, mesh == null || mesh.vertexCount == 0);
    }

    public TriMesh model() {
        return mesh;
    }

    public void setShading(boolean on) {
        shading = on;
        invalidateView();
    }

    public void setPlaceholder(String text) {
        placeholder = text;
        repaint();
    }

    public void clearMeasurement() {
        picks.clear();
        repaint();
    }

    /** Reset orientation and fit the model in view. */
    public void resetView() {
        yaw = Math.toRadians(-30);
        pitch = Math.toRadians(20);
        fit();
    }

    public void fit() {
        TriMesh m = mesh;
        if (m != null) {
            computeCenter(m);
        }
        fitZoomOnly();
        invalidateView();
    }

    /** Named views: front, back, left, right, top, iso. */
    public void setView(String name) {
        switch (name) {
            case "front" -> {
                yaw = 0;
                pitch = 0;
            }
            case "back" -> {
                yaw = Math.PI;
                pitch = 0;
            }
            case "left" -> {
                yaw = Math.PI / 2;
                pitch = 0;
            }
            case "right" -> {
                yaw = -Math.PI / 2;
                pitch = 0;
            }
            case "top" -> {
                yaw = 0;
                pitch = Math.PI / 2;
            }
            default -> {
                yaw = Math.toRadians(-30);
                pitch = Math.toRadians(20);
            }
        }
        fit();
    }

    // ------------------------------------------------------------------ view maths

    private void computeCenter(TriMesh m) {
        float[] b = m.bounds();
        if (m.vertexCount == 0) {
            return;
        }
        // centre of the bounds is stable for meshes; for noisy clouds use a robust (percentile) box
        if (m.isPointCloud() && m.vertexCount > 1000) {
            int step = Math.max(1, m.vertexCount / 20000);
            int k = 0;
            float[][] ax = new float[3][(m.vertexCount + step - 1) / step];
            for (int i = 0; i < m.vertexCount; i += step, k++) {
                for (int a = 0; a < 3; a++) {
                    ax[a][k] = m.v[3 * i + a];
                }
            }
            double r = 0;
            for (int a = 0; a < 3; a++) {
                Arrays.sort(ax[a], 0, k);
                float lo = ax[a][(int) (k * 0.02)];
                float hi = ax[a][(int) (k * 0.98)];
                center[a] = (lo + hi) / 2;
                r = Math.max(r, hi - lo);
            }
            radius = Math.max(1e-3, r / 2);
        } else {
            for (int a = 0; a < 3; a++) {
                center[a] = (b[a] + b[a + 3]) / 2;
            }
            double dx = b[3] - b[0];
            double dy = b[4] - b[1];
            double dz = b[5] - b[2];
            radius = Math.max(1e-3, Math.sqrt(dx * dx + dy * dy + dz * dz) / 2);
        }
    }

    private void fitZoomOnly() {
        zoom = 1;
        panX = 0;
        panY = 0;
    }

    /** World→view rotation (row-major 3x3): view x right, y up, z towards the viewer. */
    private double[] viewRotation() {
        // base: data "up" becomes view +y, the data "front" faces the viewer
        double[] base = up == Up.Z
                ? new double[]{1, 0, 0, 0, 0, 1, 0, -1, 0}
                : new double[]{1, 0, 0, 0, -1, 0, 0, 0, -1};
        double cy = Math.cos(yaw);
        double sy = Math.sin(yaw);
        double cp = Math.cos(pitch);
        double sp = Math.sin(pitch);
        double[] ry = {cy, 0, sy, 0, 1, 0, -sy, 0, cy};
        double[] rx = {1, 0, 0, 0, cp, -sp, 0, sp, cp};
        return mul3(rx, mul3(ry, base));
    }

    private static double[] mul3(double[] a, double[] b) {
        double[] r = new double[9];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
            }
        }
        return r;
    }

    private void zoomAt(int x, int y, double f) {
        int w = getWidth();
        int h = getHeight();
        double ox = w / 2.0 + panX;
        double oy = h / 2.0 + panY;
        double nz = Math.clamp(zoom * f, 0.05, 200);
        double k = nz / zoom;
        // keep the point under the cursor fixed
        panX = x - (x - ox) * k - w / 2.0;
        panY = y - (y - oy) * k - h / 2.0;
        zoom = nz;
        invalidateView();
    }

    private void invalidateView() {
        dirty = true;
        repaint();
    }

    /** World coordinates of the visible surface under a pixel, from the last render; null if none. */
    private double[] surfacePoint(int x, int y) {
        if (zbuf == null || image == null || lastR == null || x < 0 || y < 0 || x >= image.getWidth() || y >= image.getHeight()) {
            return null;
        }
        float z = zbuf[y * image.getWidth() + x];
        if (z == Float.NEGATIVE_INFINITY) {
            return null;
        }
        double vx = (x + 0.5 - lastOx) / lastS;
        double vy = -(y + 0.5 - lastOy) / lastS;
        double[] r = lastR;
        // inverse rotation = transpose
        return new double[]{
            r[0] * vx + r[3] * vy + r[6] * z + center[0],
            r[1] * vx + r[4] * vy + r[7] * z + center[1],
            r[2] * vx + r[5] * vy + r[8] * z + center[2]};
    }

    // ------------------------------------------------------------------ rendering

    private void render(int w, int h) {
        if (image == null || image.getWidth() != w || image.getHeight() != h) {
            image = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
            zbuf = new float[w * h];
            idbuf = new int[w * h];
        }
        int[] px = ((DataBufferInt) image.getRaster().getDataBuffer()).getData();
        // background gradient
        for (int y = 0; y < h; y++) {
            double t = y / (double) Math.max(1, h - 1);
            int c = lerp(BG_TOP.getRGB(), BG_BOTTOM.getRGB(), t);
            Arrays.fill(px, y * w, (y + 1) * w, c);
        }
        Arrays.fill(zbuf, Float.NEGATIVE_INFINITY);
        Arrays.fill(idbuf, -1);
        TriMesh m = mesh;
        if (m == null || m.vertexCount == 0) {
            return;
        }
        long t0 = System.nanoTime();
        double[] r = viewRotation();
        double s = zoom * Math.min(w, h) / (2.3 * radius);
        double ox = w / 2.0 + panX;
        double oy = h / 2.0 + panY;
        lastR = r;
        lastS = s;
        lastOx = ox;
        lastOy = oy;

        int nv = m.vertexCount;
        float[] sx = new float[nv];
        float[] sy = new float[nv];
        float[] sz = new float[nv];
        float[] shade = new float[nv];
        // light from the upper left, slightly in front (view space), plus a weaker fill light
        double[] l1 = norm(-0.45, 0.6, 0.65);
        double[] l2 = norm(0.6, -0.2, 0.75);
        boolean lit = shading && hasNormals(m);
        IntStream.range(0, (nv + 8191) / 8192).parallel().forEach(chunk -> {
            int end = Math.min(nv, (chunk + 1) * 8192);
            for (int i = chunk * 8192; i < end; i++) {
                double x = m.v[3 * i] - center[0];
                double y = m.v[3 * i + 1] - center[1];
                double z = m.v[3 * i + 2] - center[2];
                double vx = r[0] * x + r[1] * y + r[2] * z;
                double vy = r[3] * x + r[4] * y + r[5] * z;
                double vz = r[6] * x + r[7] * y + r[8] * z;
                sx[i] = (float) (ox + vx * s);
                sy[i] = (float) (oy - vy * s);
                sz[i] = (float) vz;
                if (lit) {
                    double nx = m.n[3 * i];
                    double ny = m.n[3 * i + 1];
                    double nz = m.n[3 * i + 2];
                    double wx = r[0] * nx + r[1] * ny + r[2] * nz;
                    double wy = r[3] * nx + r[4] * ny + r[5] * nz;
                    double wz = r[6] * nx + r[7] * ny + r[8] * nz;
                    if (wz < 0) { // two-sided lighting
                        wx = -wx;
                        wy = -wy;
                        wz = -wz;
                    }
                    double d1 = Math.max(0, wx * l1[0] + wy * l1[1] + wz * l1[2]);
                    double d2 = Math.max(0, wx * l2[0] + wy * l2[1] + wz * l2[2]);
                    // Blinn-ish highlight towards the viewer for a bit of gloss
                    double hz = Math.pow(Math.max(0, wz), 24) * 0.12;
                    shade[i] = (float) Math.min(1.15, 0.16 + 0.72 * d1 + 0.22 * d2 + hz);
                } else {
                    shade[i] = 1f;
                }
            }
        });

        // upper bound at least 1: Math.clamp rejects min > max (h is 0 before the view is laid out)
        int bands = Math.clamp(Runtime.getRuntime().availableProcessors() * 4L, 1, Math.max(1, h));
        int bandH = (h + bands - 1) / bands;
        if (m.isPointCloud()) {
            drawPoints(m, sx, sy, sz, shade, w, h, px, bands, bandH, s);
        } else {
            drawTriangles(m, sx, sy, sz, shade, w, h, px, bands, bandH);
        }
        lastRenderMs = (System.nanoTime() - t0) / 1_000_000;
    }

    private static boolean hasNormals(TriMesh m) {
        int step = Math.max(1, m.vertexCount / 100);
        for (int i = 0; i < m.vertexCount; i += step) {
            if (m.n[3 * i] != 0 || m.n[3 * i + 1] != 0 || m.n[3 * i + 2] != 0) {
                return true;
            }
        }
        return false;
    }

    private void drawTriangles(TriMesh m, float[] sx, float[] sy, float[] sz, float[] shade, int w, int h,
                               int[] px, int bands, int bandH) {
        int nt = m.triangleCount();
        int[] tri = m.tri;
        // bin triangles into horizontal bands (two passes: count, then fill)
        int[] counts = new int[bands + 1];
        short[] b0 = new short[nt];
        short[] b1 = new short[nt];
        for (int t = 0; t < nt; t++) {
            int a = tri[3 * t];
            int b = tri[3 * t + 1];
            int c = tri[3 * t + 2];
            float minY = Math.min(sy[a], Math.min(sy[b], sy[c]));
            float maxY = Math.max(sy[a], Math.max(sy[b], sy[c]));
            float minX = Math.min(sx[a], Math.min(sx[b], sx[c]));
            float maxX = Math.max(sx[a], Math.max(sx[b], sx[c]));
            if (maxY < 0 || minY >= h || maxX < 0 || minX >= w) {
                b0[t] = 1;
                b1[t] = 0;
                continue;
            }
            int lo = Math.max(0, (int) minY) / bandH;
            int hi = Math.min(h - 1, (int) maxY) / bandH;
            b0[t] = (short) lo;
            b1[t] = (short) hi;
            for (int k = lo; k <= hi; k++) {
                counts[k + 1]++;
            }
        }
        for (int k = 0; k < bands; k++) {
            counts[k + 1] += counts[k];
        }
        int[] list = new int[counts[bands]];
        int[] fill = Arrays.copyOf(counts, bands);
        for (int t = 0; t < nt; t++) {
            for (int k = b0[t]; k <= b1[t]; k++) {
                list[fill[k]++] = t;
            }
        }
        IntStream.range(0, bands).parallel().forEach(band -> {
            int yStart = band * bandH;
            int yEnd = Math.min(h, yStart + bandH);
            for (int li = counts[band]; li < counts[band + 1]; li++) {
                int t = list[li];
                int a = tri[3 * t];
                int b = tri[3 * t + 1];
                int c = tri[3 * t + 2];
                rasterize(sx[a], sy[a], sz[a], shade[a], sx[b], sy[b], sz[b], shade[b], sx[c], sy[c], sz[c], shade[c],
                        t, yStart, yEnd, w, px);
            }
        });
    }

    private void rasterize(float x0, float y0, float z0, float s0, float x1, float y1, float z1, float s1,
                           float x2, float y2, float z2, float s2, int id, int yStart, int yEnd, int w, int[] px) {
        float area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
        if (Math.abs(area) < 1e-9f) {
            return;
        }
        int minX = Math.max(0, (int) Math.floor(Math.min(x0, Math.min(x1, x2))));
        int maxX = Math.min(w - 1, (int) Math.ceil(Math.max(x0, Math.max(x1, x2))));
        int minY = Math.max(yStart, (int) Math.floor(Math.min(y0, Math.min(y1, y2))));
        int maxY = Math.min(yEnd - 1, (int) Math.ceil(Math.max(y0, Math.max(y1, y2))));
        float inv = 1f / area;
        int base = MATERIAL; // meshes use one material; vertex colours are for point clouds
        for (int y = minY; y <= maxY; y++) {
            float py = y + 0.5f;
            for (int x = minX; x <= maxX; x++) {
                float pxf = x + 0.5f;
                float w0 = ((x1 - pxf) * (y2 - py) - (x2 - pxf) * (y1 - py)) * inv;
                float w1 = ((x2 - pxf) * (y0 - py) - (x0 - pxf) * (y2 - py)) * inv;
                float w2 = 1f - w0 - w1;
                if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) {
                    continue;
                }
                float z = w0 * z0 + w1 * z1 + w2 * z2;
                int i = y * w + x;
                if (z > zbuf[i]) {
                    zbuf[i] = z;
                    idbuf[i] = id;
                    float sh = w0 * s0 + w1 * s1 + w2 * s2;
                    px[i] = scale(base, sh);
                }
            }
        }
    }

    private void drawPoints(TriMesh m, float[] sx, float[] sy, float[] sz, float[] shade, int w, int h, int[] px,
                            int bands, int bandH, double s) {
        int size = Math.clamp(Math.round(s * 0.25 * pointSpacing(m)), 1, 4);
        float zmin = Float.MAX_VALUE;
        float zmax = -Float.MAX_VALUE;
        for (float z : sz) {
            zmin = Math.min(zmin, z);
            zmax = Math.max(zmax, z);
        }
        final float zlo = zmin;
        final float zspan = Math.max(1e-6f, zmax - zmin);
        boolean lit = shading && hasNormals(m);
        IntStream.range(0, bands).parallel().forEach(band -> {
            int yStart = band * bandH;
            int yEnd = Math.min(h, yStart + bandH);
            for (int i = 0; i < m.vertexCount; i++) {
                int x0 = (int) sx[i];
                int y0 = (int) sy[i];
                if (y0 + size <= yStart || y0 >= yEnd || x0 + size <= 0 || x0 >= w) {
                    continue;
                }
                int base = m.rgb != null ? m.rgb[i] : MATERIAL;
                float sh = lit ? shade[i] : (shading ? 0.55f + 0.45f * (sz[i] - zlo) / zspan : 1f);
                int col = scale(base, sh);
                for (int yy = Math.max(yStart, y0); yy < Math.min(yEnd, y0 + size); yy++) {
                    for (int xx = Math.max(0, x0); xx < Math.min(w, x0 + size); xx++) {
                        int k = yy * w + xx;
                        if (sz[i] > zbuf[k]) {
                            zbuf[k] = sz[i];
                            idbuf[k] = i;
                            px[k] = col;
                        }
                    }
                }
            }
        });
    }

    /** Typical distance between neighbouring points (mm), estimated from the bounds and the count. */
    private double pointSpacing(TriMesh m) {
        if (bounds == null || m.vertexCount == 0) {
            return 1;
        }
        double dx = bounds[3] - bounds[0];
        double dy = bounds[4] - bounds[1];
        double dz = bounds[5] - bounds[2];
        double area = 2 * (dx * dy + dy * dz + dx * dz) / 3; // rough visible surface
        return Math.sqrt(Math.max(1e-9, area / m.vertexCount));
    }

    // ------------------------------------------------------------------ painting

    @Override
    protected void paintComponent(Graphics g) {
        int w = getWidth();
        int h = getHeight();
        if (w <= 0 || h <= 0) {
            return;
        }
        if (dirty || image == null || image.getWidth() != w || image.getHeight() != h) {
            render(w, h);
            dirty = false;
        }
        Graphics2D g2 = (Graphics2D) g.create();
        g2.drawImage(image, 0, 0, null);
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        TriMesh m = mesh;
        if (m == null || m.vertexCount == 0) {
            g2.setColor(new Color(0xb8bcc4));
            g2.drawString(placeholder, 16, 26);
            g2.dispose();
            return;
        }
        drawAxes(g2, h);
        drawPicks(g2);
        // info box
        String size = bounds == null ? "" : String.format(Locale.ROOT, "%.1f × %.1f × %.1f mm",
                bounds[3] - bounds[0], bounds[4] - bounds[1], bounds[5] - bounds[2]);
        String what = m.isPointCloud() ? String.format(Locale.ROOT, "%,d points", m.vertexCount)
                : String.format(Locale.ROOT, "%,d triangles", m.triangleCount());
        List<String> lines = new ArrayList<>();
        if (!title.isEmpty()) {
            lines.add(title);
        }
        lines.add(what + "  ·  " + size);
        if (picks.size() == 2) {
            double[] a = picks.get(0);
            double[] b = picks.get(1);
            double d = Math.sqrt(sq(a[0] - b[0]) + sq(a[1] - b[1]) + sq(a[2] - b[2]));
            lines.add(String.format(Locale.ROOT, "Distance: %.2f mm  (dx %.2f, dy %.2f, dz %.2f)", d,
                    Math.abs(a[0] - b[0]), Math.abs(a[1] - b[1]), Math.abs(a[2] - b[2])));
        } else if (picks.size() == 1) {
            lines.add("Click a second point to measure");
        }
        box(g2, lines, 10, 10, true);
        var foot = new ArrayList<String>();
        if (!hover.isEmpty()) {
            foot.add(hover);
        }
        foot.add("drag: rotate · right-drag: pan · wheel: zoom · click: measure · double-click: fit   (" + lastRenderMs + " ms)");
        box(g2, foot, 10, h - 10, false);
        g2.dispose();
    }

    private void drawAxes(Graphics2D g2, int h) {
        double[] r = lastR == null ? viewRotation() : lastR;
        int cx = getWidth() - 46;
        int cy = h - 70;
        String[] names = {"X", "Y", "Z"};
        Color[] cols = {new Color(0xe5534b), new Color(0x57ab5a), new Color(0x539bf5)};
        g2.setStroke(new BasicStroke(2f));
        for (int a = 0; a < 3; a++) {
            double vx = r[a];
            double vy = r[3 + a];
            int ex = (int) (cx + vx * 26);
            int ey = (int) (cy - vy * 26);
            g2.setColor(cols[a]);
            g2.drawLine(cx, cy, ex, ey);
            g2.drawString(names[a], ex + (vx >= 0 ? 3 : -10), ey + (vy >= 0 ? -2 : 11));
        }
    }

    private void drawPicks(Graphics2D g2) {
        if (picks.isEmpty() || lastR == null) {
            return;
        }
        var sp = new int[picks.size()][];
        for (int i = 0; i < picks.size(); i++) {
            double[] p = picks.get(i);
            double x = p[0] - center[0];
            double y = p[1] - center[1];
            double z = p[2] - center[2];
            double[] r = lastR;
            double vx = r[0] * x + r[1] * y + r[2] * z;
            double vy = r[3] * x + r[4] * y + r[5] * z;
            sp[i] = new int[]{(int) (lastOx + vx * lastS), (int) (lastOy - vy * lastS)};
        }
        if (sp.length == 2) {
            g2.setStroke(new BasicStroke(2f));
            g2.setColor(new Color(255, 210, 70));
            g2.drawLine(sp[0][0], sp[0][1], sp[1][0], sp[1][1]);
        }
        for (int[] q : sp) {
            g2.setColor(Color.BLACK);
            g2.fillOval(q[0] - 5, q[1] - 5, 10, 10);
            g2.setColor(new Color(255, 210, 70));
            g2.fillOval(q[0] - 3, q[1] - 3, 6, 6);
        }
    }

    private static void box(Graphics2D g2, List<String> lines, int x, int y, boolean top) {
        g2.setFont(g2.getFont().deriveFont(Font.PLAIN, 12f));
        FontMetrics fm = g2.getFontMetrics();
        int lh = fm.getHeight();
        int wmax = 0;
        for (String s : lines) {
            wmax = Math.max(wmax, fm.stringWidth(s));
        }
        int bh = lh * lines.size() + 8;
        int by = top ? y : y - bh;
        g2.setColor(new Color(0, 0, 0, 140));
        g2.fillRoundRect(x, by, wmax + 16, bh, 8, 8);
        g2.setColor(new Color(0xe6e8ec));
        for (int i = 0; i < lines.size(); i++) {
            g2.drawString(lines.get(i), x + 8, by + 4 + fm.getAscent() + i * lh);
        }
    }

    // ------------------------------------------------------------------ helpers

    private static double sq(double v) {
        return v * v;
    }

    private static double[] norm(double x, double y, double z) {
        double l = Math.sqrt(x * x + y * y + z * z);
        return new double[]{x / l, y / l, z / l};
    }

    private static int scale(int rgb, float t) {
        int r = Math.min(255, (int) (((rgb >> 16) & 0xff) * t));
        int g = Math.min(255, (int) (((rgb >> 8) & 0xff) * t));
        int b = Math.min(255, (int) ((rgb & 0xff) * t));
        return (r << 16) | (g << 8) | b;
    }

    private static int lerp(int a, int b, double t) {
        int r = (int) (((a >> 16) & 0xff) * (1 - t) + ((b >> 16) & 0xff) * t);
        int g = (int) (((a >> 8) & 0xff) * (1 - t) + ((b >> 8) & 0xff) * t);
        int bl = (int) ((a & 0xff) * (1 - t) + (b & 0xff) * t);
        return (r << 16) | (g << 8) | bl;
    }
}
