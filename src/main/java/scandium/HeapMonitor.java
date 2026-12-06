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

import java.awt.Color;
import java.awt.Cursor;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.FontMetrics;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;

import javax.swing.JComponent;
import javax.swing.Timer;

/**
 * Status-bar heap meter. The filled bar is the heap in use now; the dark tick marks the live data
 * left after the last GC, which is what decides "low memory". Color follows {@link MemoryGuard.Level}.
 * Click to run a garbage collection.
 */
public final class HeapMonitor extends JComponent {

    private static final long serialVersionUID = 1L;
	private static final Color OK = new Color(0x3c9a5f);
    private static final Color LOW = new Color(0xd9a21b);
    private static final Color CRITICAL = new Color(0xd0453a);
    private static final Color TRACK = new Color(0xdcdcdc);
    private static final Color BORDER = new Color(0x9a9a9a);

    private final transient MemoryGuard guard = MemoryGuard.get();
    private transient MemoryGuard.Status status;
    private final Timer timer;

    public HeapMonitor() {
        setPreferredSize(new Dimension(230, 18));
        setMinimumSize(new Dimension(120, 18));
        setCursor(Cursor.getPredefinedCursor(Cursor.HAND_CURSOR));
        setFont(getFont() == null ? new Font(Font.SANS_SERIF, Font.PLAIN, 11) : getFont());
        addMouseListener(new MouseAdapter() {
            @Override
            public void mouseClicked(MouseEvent e) {
                System.gc();
                refresh();
            }
        });
        timer = new Timer(1000, _ -> refresh());
        timer.start();
        refresh();
    }

    public void refresh() {
        status = guard.poll();
        MemoryGuard.Status s = status;
        setToolTipText(String.format("<html>Heap in use: <b>%s</b> (%.0f%%)<br>"
                        + "Live after last GC: %s (%.0f%%)<br>Committed: %s<br>Limit (-Xmx): %s<br>"
                        + "Low at %.0f%% live, critical at %.0f%%%s<br><i>Click to run garbage collection</i></html>",
                MemoryGuard.formatBytes(s.used()), 100 * s.usedFraction(),
                MemoryGuard.formatBytes(s.liveAfterGc()), 100 * s.liveFraction(),
                MemoryGuard.formatBytes(s.committed()), MemoryGuard.formatBytes(s.max()),
                100 * MemoryGuard.LOW_FRACTION, 100 * MemoryGuard.CRITICAL_FRACTION,
                guard.oomCount() > 0 ? "<br><font color='#d0453a'>Out-of-memory errors: " + guard.oomCount()
                        + " (last: " + guard.lastOomWhere() + ")</font>" : ""));
        repaint();
    }

    @Override
    public void removeNotify() {
        timer.stop();
        super.removeNotify();
    }

    @Override
    public void addNotify() {
        super.addNotify();
        timer.start();
    }

    @Override
    protected void paintComponent(Graphics g) {
        MemoryGuard.Status s = status;
        if (s == null) {
            return;
        }
        Graphics2D g2 = (Graphics2D) g.create();
        g2.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
        int w = getWidth() - 1;
        int h = getHeight() - 1;
        g2.setColor(TRACK);
        g2.fillRect(0, 0, w, h);
        Color fill = switch (s.level()) {
            case OK -> OK;
            case LOW -> LOW;
            case CRITICAL, OUT_OF_MEMORY -> CRITICAL;
        };
        int used = (int) Math.round(w * Math.min(1, s.usedFraction()));
        g2.setColor(fill);
        g2.fillRect(0, 0, used, h);
        // live-after-GC marker
        int live = (int) Math.round(w * Math.min(1, s.liveFraction()));
        g2.setColor(Color.DARK_GRAY);
        g2.fillRect(Math.max(0, live - 1), 0, 2, h);
        g2.setColor(BORDER);
        g2.drawRect(0, 0, w, h);

        String text = (s.level() == MemoryGuard.Level.OUT_OF_MEMORY ? "OUT OF MEMORY  " : "Heap ")
                + MemoryGuard.formatBytes(s.used()) + " / " + MemoryGuard.formatBytes(s.max());
        FontMetrics fm = g2.getFontMetrics();
        int tx = (w - fm.stringWidth(text)) / 2;
        int ty = (h - fm.getHeight()) / 2 + fm.getAscent() + 1;
        g2.setColor(new Color(255, 255, 255, 170));
        g2.drawString(text, tx + 1, ty + 1);
        g2.setColor(Color.BLACK);
        g2.drawString(text, tx, ty);
        g2.dispose();
    }
}
