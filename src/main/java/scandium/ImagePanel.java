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

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.Point;
import java.awt.RenderingHints;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.image.BufferedImage;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiConsumer;

import javax.swing.JPanel;

/** Shows an image scaled to fit, maps mouse positions to image pixels and draws point markers. */
public final class ImagePanel extends JPanel {

    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile BufferedImage image;
    private final List<Point> markers = new ArrayList<>();
    private String overlay = "";
    private String placeholder;
    private transient BiConsumer<Point, MouseEvent> clickHandler;
    private transient BiConsumer<Point, MouseEvent> hoverHandler;

    public ImagePanel(String placeholder) {
        this.placeholder = placeholder;
        setBackground(Color.BLACK);
        var ma = new MouseAdapter() {
            @Override
            public void mouseClicked(MouseEvent e) {
                Point p = toImage(e.getX(), e.getY());
                if (p != null && clickHandler != null) {
                    clickHandler.accept(p, e);
                }
            }

            @Override
            public void mouseMoved(MouseEvent e) {
                if (hoverHandler != null) {
                    hoverHandler.accept(toImage(e.getX(), e.getY()), e);
                }
            }
        };
        addMouseListener(ma);
        addMouseMotionListener(ma);
    }

    public void setImage(BufferedImage img) {
        this.image = img;
        repaint();
    }

    public BufferedImage image() {
        return image;
    }

    public void setPlaceholder(String text) {
        placeholder = text;
        repaint();
    }

    public void onClick(BiConsumer<Point, MouseEvent> handler) {
        clickHandler = handler;
    }

    public void onHover(BiConsumer<Point, MouseEvent> handler) {
        hoverHandler = handler;
    }

    public void setMarkers(List<Point> pts, String text) {
        markers.clear();
        markers.addAll(pts);
        overlay = text == null ? "" : text;
        repaint();
    }

    private double[] layout(BufferedImage img) {
        double s = Math.min(getWidth() / (double) img.getWidth(), getHeight() / (double) img.getHeight());
        double ox = (getWidth() - img.getWidth() * s) / 2;
        double oy = (getHeight() - img.getHeight() * s) / 2;
        return new double[]{s, ox, oy};
    }

    private Point toImage(int x, int y) {
        BufferedImage img = image;
        if (img == null) {
            return null;
        }
        double[] l = layout(img);
        int ix = (int) ((x - l[1]) / l[0]);
        int iy = (int) ((y - l[2]) / l[0]);
        if (ix < 0 || iy < 0 || ix >= img.getWidth() || iy >= img.getHeight()) {
            return null;
        }
        return new Point(ix, iy);
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        BufferedImage img = image;
        if (img == null) {
            g2.setColor(Color.LIGHT_GRAY);
            g2.drawString(placeholder, 20, 30);
            return;
        }
        double[] l = layout(img);
        g2.setRenderingHint(RenderingHints.KEY_INTERPOLATION, RenderingHints.VALUE_INTERPOLATION_BILINEAR);
        g2.drawImage(img, (int) l[1], (int) l[2], (int) (img.getWidth() * l[0]), (int) (img.getHeight() * l[0]), null);
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g2.setStroke(new BasicStroke(2f));
        Point prev = null;
        for (Point p : markers) {
            int sx = (int) (l[1] + (p.x + 0.5) * l[0]);
            int sy = (int) (l[2] + (p.y + 0.5) * l[0]);
            g2.setColor(Color.WHITE);
            g2.drawOval(sx - 6, sy - 6, 12, 12);
            g2.setColor(Color.MAGENTA);
            g2.drawLine(sx - 3, sy, sx + 3, sy);
            g2.drawLine(sx, sy - 3, sx, sy + 3);
            if (prev != null) {
                g2.setColor(Color.WHITE);
                g2.drawLine((int) (l[1] + (prev.x + 0.5) * l[0]), (int) (l[2] + (prev.y + 0.5) * l[0]), sx, sy);
            }
            prev = p;
        }
        if (!overlay.isEmpty()) {
            g2.setColor(new Color(0, 0, 0, 170));
            int tw = g2.getFontMetrics().stringWidth(overlay);
            g2.fillRoundRect(8, 8, tw + 16, 24, 8, 8);
            g2.setColor(Color.WHITE);
            g2.drawString(overlay, 16, 25);
        }
    }
}
