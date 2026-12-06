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

import java.awt.Dialog;
import java.awt.Window;

import javax.swing.JComponent;
import javax.swing.SwingUtilities;

/** Helpers for dialogs built with JOptionPane. */
final class Dialogs {

    private Dialogs() {
    }

    /**
     * Makes the dialog that will show this content resizable. JOptionPane creates its dialogs
     * fixed-size; a hierarchy listener notices when the content is placed into the dialog and
     * switches resizing on (as in droid64's GuiHelper).
     *
     * @return the content, for use inline
     */
    static <T extends JComponent> T resizable(T content) {
        content.addHierarchyListener(_ -> makeResizable(SwingUtilities.getWindowAncestor(content)));
        return content;
    }

    private static void makeResizable(Window window) {
        if (window instanceof Dialog dialog && !dialog.isResizable()) {
            dialog.setResizable(true);
        }
    }
}
