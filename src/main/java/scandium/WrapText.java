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
import java.awt.Dimension;
import java.awt.Font;

import javax.swing.JTextPane;
import javax.swing.SwingUtilities;
import javax.swing.UIManager;
import javax.swing.text.BadLocationException;
import javax.swing.text.SimpleAttributeSet;
import javax.swing.text.StyleConstants;
import javax.swing.text.StyledDocument;
import javax.swing.text.View;

/**
 * Read-only help text that wraps to whatever width the layout gives it (re-wrapping when the
 * window is resized), unlike HTML labels with a fixed width. {@code **bold**} marks bold runs.
 */
public final class WrapText extends JTextPane {

    private static final long serialVersionUID = 1L;
	private int lastWidth = -1;

    public WrapText(String text) {
        setEditable(false);
        setFocusable(false);
        setOpaque(false);
        setBorder(null);
        setHighlighter(null);
        Font f = UIManager.getFont("Label.font");
        if (f != null) {
            setFont(f.deriveFont(f.getSize2D() * 0.88f));
        }
        setForeground(new Color(0x6a6a6a));
        setMarkup(text);
    }

    /** Replaces the text; {@code **…**} is shown bold, everything else plain. */
    public void setMarkup(String text) {
        StyledDocument doc = getStyledDocument();
        try {
            doc.remove(0, doc.getLength());
            var plain = new SimpleAttributeSet();
            var bold = new SimpleAttributeSet();
            StyleConstants.setBold(bold, true);
            String[] parts = text.split("\\*\\*", -1);
            for (int i = 0; i < parts.length; i++) {
                doc.insertString(doc.getLength(), parts[i], i % 2 == 1 ? bold : plain);
            }
        } catch (BadLocationException _) {
            setText(text.replace("**", ""));
        }
        revalidate();
        repaint();
    }

    /**
     * Narrow preferred width (the layout stretches it to the column) and the height needed for the
     * current width, so the text never forces the panel wider and grows downwards instead.
     */
    @Override
    public Dimension getPreferredSize() {
        int w = getWidth() > 0 ? getWidth() : 220;
        View root = getUI().getRootView(this);
        root.setSize(w, Integer.MAX_VALUE);
        int h = (int) Math.ceil(root.getPreferredSpan(View.Y_AXIS));
        return new Dimension(60, h + getInsets().top + getInsets().bottom);
    }

    @Override
    public Dimension getMinimumSize() {
        return new Dimension(40, getPreferredSize().height);
    }

    @Override
    public void setBounds(int x, int y, int width, int height) {
        super.setBounds(x, y, width, height);
        if (width != lastWidth) {
            lastWidth = width;
            SwingUtilities.invokeLater(this::revalidate); // height depends on the new width
        }
    }
}
