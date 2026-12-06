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

import java.awt.BorderLayout;
import java.awt.Component;
import java.awt.Dimension;
import java.awt.FlowLayout;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.Insets;
import java.awt.Point;
import java.awt.event.MouseEvent;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

import javax.imageio.ImageIO;
import javax.swing.BorderFactory;
import javax.swing.Box;
import javax.swing.ButtonGroup;
import javax.swing.JButton;
import javax.swing.JCheckBox;
import javax.swing.JComboBox;
import javax.swing.JComponent;
import javax.swing.JFileChooser;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JRadioButton;
import javax.swing.JScrollPane;
import javax.swing.JSpinner;
import javax.swing.JSplitPane;
import javax.swing.JTabbedPane;
import javax.swing.JTextField;
import javax.swing.SpinnerNumberModel;
import javax.swing.SwingUtilities;
import javax.swing.UIManager;

/** Swing GUI for the Revopoint MINI structured-light scanner. */
public final class App {

    private static final int MAX_HISTORY = 30;
    /** calibration.json written with every single-view capture. */
    private static final String CALIBRATION_JSON = """
            {
              "depth_scale_mm_per_unit": %.8f,
              "fx": %.3f,
              "fy": %.3f,
              "cx": %.3f,
              "cy": %.3f,
              "width": %d,
              "height": %d,
              "averaged_frames": %d,
              "near_mm": %.1f,
              "far_mm": %.1f
            }
            """;

    /** Calibration in use: a copy of the active scanner profile's camera (see selectScanner). */
    private final CameraModel cam = CameraModel.load();
    /** Profile of the scanner in use; null until one is known. */
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile ScannerProfile profile;
    private final JComboBox<DeviceFinder.Scanner> scannerBox = new JComboBox<>();
    private final JTextField profileName = new JTextField();
    private final WrapText profileInfo = new WrapText("");
    private boolean updatingScanners;
    private final ScannerSession session;

    // latest data (written by grabber threads)
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile DepthFrame latestDepth;
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile byte[] latestIr;
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile BufferedImage latestRgb;
    private final Deque<DepthFrame> history = new ArrayDeque<>();
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private volatile PointCloud latestCloud;

    // UI
    private final JFrame frame = new JFrame("Scandium Scanner: Revopoint MINI");
    private final ImagePanel depthView = new ImagePanel("Press Start to stream depth.");
    private final ImagePanel irView = new ImagePanel("Switch mode to \"Stereo IR\" to see the infrared cameras.");
    private final ImagePanel rgbView = new ImagePanel("RGB camera not streaming.");
    /** Kinect colour | depth preview (Room scan mode). */
    private final ImagePanel kinectView = new ImagePanel("Kinect not running: start it in the Room scan tab.");
    private final JTabbedPane imageTabs = new JTabbedPane();
    private RoomScanPanel roomScan;
    private final scandium.view.ModelViewer cloudView = new scandium.view.ModelViewer();
    private final JLabel status = new JLabel("Ready");
    private final JLabel hover = new JLabel(" ");
    /** From the jar's manifest (set in pom.xml); "dev" when run from classes. */
    static final String VERSION = java.util.Objects.requireNonNullElse(
            App.class.getPackage().getImplementationVersion(), "dev");
    private JComponent settingsPage;
    private JComponent calibrationPage;
    private javax.swing.JDialog calibrationDialog;
    private javax.swing.JDialog settingsDialog;
    private JFrame manualFrame;
    private final HeapMonitor heapMonitor = new HeapMonitor();
    /** Where the recorded scan frames are: memory or (partly) spooled to disk. */
    private final JLabel storageLabel = new JLabel("");
    private boolean memoryDialogShowing;
    private final JButton startStop = new JButton("Start");
    private final JRadioButton modeDepth = new JRadioButton("Depth", true);
    private final JRadioButton modeIr = new JRadioButton("Stereo IR");
    private final JCheckBox rgbBox = new JCheckBox("RGB camera", true);
    private final JCheckBox freezeBox = new JCheckBox("Freeze view");
    private final JCheckBox autoRange = new JCheckBox("Auto colour range", true);
    private final JCheckBox live3d = new JCheckBox("Live 3D update", true);
    private final JCheckBox shading = new JCheckBox("Depth shading", true);
    private final JSpinner nearMm = dspin(60, 0, 2000, 5);
    private final JSpinner farMm = dspin(400, 1, 5000, 5);
    private final JSpinner step = new JSpinner(new SpinnerNumberModel(2, 1, 8, 1));
    private final JSpinner avgFrames = new JSpinner(new SpinnerNumberModel(10, 1, MAX_HISTORY, 1));
    private final JCheckBox meshBox = new JCheckBox("Also export mesh", true);
    private final JTextField outDir = new JTextField(AppSettings.get().outputDir().toString(), 8);
    private final JComboBox<String> clickAction = new JComboBox<>(new String[]{
        "Measure distance", "Calibrate depth scale"});
    private final JSpinner scaleSpin = dspin(cam.scale, 1e-6, 1, 0.0001);
    private final JSpinner fxSpin = dspin(cam.fx, 50, 10000, 1);
    private final JSpinner fySpin = dspin(cam.fy, 50, 10000, 1);
    private final JSpinner cxSpin = dspin(cam.cx, 0, 640, 0.5);
    private final JSpinner cySpin = dspin(cam.cy, 0, 400, 0.5);
    private final JButton setLength = new JButton("Set real length…");

    private final List<Point> measurePts = new ArrayList<>();
    private TurntablePanel turntable;

    private App() {
        session = new ScannerSession(new ScannerSession.Listener() {
            @Override
            public void depth(DepthFrame f, long nanos) {
                onDepth(f, nanos);
            }

            @Override
            public void ir(byte[] stacked) {
                onIr(stacked);
            }

            @Override
            public void rgb(BufferedImage image) {
                onRgb(image);
            }

            @Override
            public void status(String message) {
                SwingUtilities.invokeLater(() -> status.setText(message));
            }
        });
    }

    public static void main(String[] args) {
        System.setProperty("awt.useSystemAAFontSettings", "on");
        SwingUtilities.invokeLater(() -> {
            try {
                UIManager.setLookAndFeel(UIManager.getSystemLookAndFeelClassName());
            } catch (Exception _) {
                // default look and feel is fine
            }
            MemoryGuard.get().installUncaughtHandler();
            new App().show();
        });
    }

    // ---------------------------------------------------------------- frames

    /** Arrival time (System.nanoTime) of the last frame of each kind; 0 = never. */
    private volatile long lastDepthNanos;
    private volatile long lastIrNanos;
    private volatile long lastRgbNanos;
    private JButton captureButton;

    private static boolean recent(long nanos) {
        return nanos != 0 && System.nanoTime() - nanos < 2_000_000_000L;
    }

    /** Enables the capture/record buttons only while the scanner actually delivers frames. */
    private void updateAvailability() {
        boolean depth = session.isRunning() && recent(lastDepthNanos);
        boolean any = session.isRunning() && (depth || recent(lastIrNanos) || recent(lastRgbNanos));
        if (captureButton != null) {
            captureButton.setEnabled(any);
            captureButton.setToolTipText(any
                    ? "Save the current view: averaged depth (16-bit PNG and raw), point cloud, mesh, RGB/IR images"
                    : "Start the scanner first (Scanner tab)");
        }
        if (turntable != null) {
            turntable.setDepthAvailable(depth);
        }
    }

    private void onDepth(DepthFrame f, long nanos) {
        lastDepthNanos = System.nanoTime();
        latestDepth = f;
        TurntablePanel tt = turntable;
        if (tt != null) {
            tt.offer(f, nanos);
        }
        synchronized (history) {
            history.addLast(f);
            while (history.size() > MAX_HISTORY) {
                history.removeFirst();
            }
        }
        if (freezeBox.isSelected()) {
            return;
        }
        float lo;
        float hi;
        if (autoRange.isSelected()) {
            float[] r = Colormap.percentileRange(f, 0.02, 0.98);
            if (r == null) {
                r = new float[]{0, 1};
            }
            lo = r[0];
            hi = r[1];
        } else {
            lo = (float) (num(nearMm) / cam.scale);
            hi = (float) (num(farMm) / cam.scale);
        }
        BufferedImage img = Colormap.depthImage(f, lo, hi);
        PointCloud cloud = null;
        if (live3d.isSelected()) {
            cloud = PointCloud.fromDepth(f, cam, num(nearMm), num(farMm), (Integer) step.getValue(), false);
            latestCloud = cloud;
        }
        PointCloud c = cloud;
        SwingUtilities.invokeLater(() -> {
            depthView.setImage(img);
            if (c != null) {
                cloudView.setCloud(c);
            }
        });
    }

    private void onIr(byte[] stacked) {
        lastIrNanos = System.nanoTime();
        latestIr = stacked;
        if (freezeBox.isSelected()) {
            return;
        }
        // side-by-side view of the two cameras
        int w = ScannerSession.W;
        int h = ScannerSession.H;
        BufferedImage img = new BufferedImage(w * 2, h, BufferedImage.TYPE_BYTE_GRAY);
        byte[] dst = ((java.awt.image.DataBufferByte) img.getRaster().getDataBuffer()).getData();
        for (int y = 0; y < h; y++) {
            System.arraycopy(stacked, y * w, dst, y * 2 * w, w);
            System.arraycopy(stacked, (h + y) * w, dst, y * 2 * w + w, w);
        }
        int saturated = 0;
        for (int i = 0; i < stacked.length; i += 13) {
            if ((stacked[i] & 0xff) >= 250) {
                saturated++;
            }
        }
        double satPct = 100.0 * saturated / (stacked.length / 13.0);
        String note = satPct > 20
                ? String.format("%.0f%% saturated: too bright. Dim the lights or move the scanner further away.", satPct)
                : String.format("%.0f%% saturated", satPct);
        SwingUtilities.invokeLater(() -> {
            irView.setImage(img);
            irView.setMarkers(List.of(), note);
        });
    }

    private void onRgb(BufferedImage img) {
        lastRgbNanos = System.nanoTime();
        latestRgb = img;
        if (freezeBox.isSelected()) {
            return;
        }
        SwingUtilities.invokeLater(() -> rgbView.setImage(img));
    }

    // ---------------------------------------------------------------- UI

    private void show() {
        var tabs = imageTabs;
        tabs.addTab("Depth", depthView);
        tabs.addTab("Stereo IR", irView);
        tabs.addTab("RGB", rgbView);
        tabs.addTab("Kinect", null, kinectView, "Kinect colour (left) and depth (right), for room scans");

        var viewerPanel = new JPanel(new BorderLayout());
        viewerPanel.add(buildViewerToolbar(), BorderLayout.NORTH);
        viewerPanel.add(cloudView, BorderLayout.CENTER);
        var views = new JSplitPane(JSplitPane.HORIZONTAL_SPLIT, tabs, viewerPanel);
        views.setResizeWeight(0.5);
        views.setDividerLocation(620);

        JComponent controls = buildControls();
        controls.setPreferredSize(new Dimension(360, 600));

        var statusBar = new JPanel(new BorderLayout());
        statusBar.setBorder(BorderFactory.createEmptyBorder(3, 8, 3, 8));
        statusBar.add(status, BorderLayout.WEST);
        var statusRight = new JPanel(new FlowLayout(FlowLayout.RIGHT, 10, 0));
        statusRight.setOpaque(false);
        statusRight.add(hover);
        statusRight.add(storageLabel);
        statusRight.add(heapMonitor);
        new javax.swing.Timer(1000, _ -> updateStorageLabel()).start();
        new javax.swing.Timer(500, _ -> updateAvailability()).start();
        statusBar.add(statusRight, BorderLayout.EAST);

        frame.setLayout(new BorderLayout());
        frame.add(views, BorderLayout.CENTER);
        frame.add(controls, BorderLayout.EAST);
        frame.add(statusBar, BorderLayout.SOUTH);
        frame.setJMenuBar(buildMenuBar());
        frame.setDefaultCloseOperation(javax.swing.WindowConstants.DISPOSE_ON_CLOSE);
        frame.addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosed(WindowEvent e) {
                session.stop();
                if (roomScan != null) {
                    roomScan.shutdown();
                }
                System.exit(0);
            }
        });
        frame.setSize(1500, 820);
        frame.setLocationRelativeTo(null);

        depthView.onHover(this::onDepthHover);
        depthView.onClick(this::onDepthClick);
        tabs.addChangeListener(_ -> {
            // switching to the IR tab switches the scanner's stream mode
            boolean irTab = tabs.getSelectedComponent() == irView;
            if (irTab && modeDepth.isSelected() && session.isRunning()) {
                modeIr.setSelected(true);
                restartIfRunning();
            } else if (tabs.getSelectedComponent() == depthView && modeIr.isSelected() && session.isRunning()) {
                modeDepth.setSelected(true);
                restartIfRunning();
            }
        });
        modeIr.addActionListener(_ -> {
            tabs.setSelectedComponent(irView);
            restartIfRunning();
        });
        modeDepth.addActionListener(_ -> {
            tabs.setSelectedComponent(depthView);
            restartIfRunning();
        });

        installMemoryHandling();
        frame.setVisible(true);
        status.setText(findDeviceSummary());
        refreshScanners();
        new javax.swing.Timer(2000, _ -> {
            if (!session.isRunning()) {
                refreshScanners();
            }
        }).start();
    }

    /** Panel that always takes the scroll viewport's width, so nothing ends up off to the right. */
    private static final class WidthTrackingPanel extends JPanel implements javax.swing.Scrollable {
        private static final long serialVersionUID = 1L;

		@Override
        public Dimension getPreferredScrollableViewportSize() {
            return getPreferredSize();
        }

        @Override
        public int getScrollableUnitIncrement(java.awt.Rectangle r, int orientation, int direction) {
            return 16;
        }

        @Override
        public int getScrollableBlockIncrement(java.awt.Rectangle r, int orientation, int direction) {
            return r.height;
        }

        @Override
        public boolean getScrollableTracksViewportWidth() {
            return true;
        }

        @Override
        public boolean getScrollableTracksViewportHeight() {
            return false;
        }
    }

    // ---------------------------------------------------------------- menus

    private javax.swing.JMenuBar buildMenuBar() {
        var bar = new javax.swing.JMenuBar();
        int ctrl = java.awt.Toolkit.getDefaultToolkit().getMenuShortcutKeyMaskEx();

        var file = new javax.swing.JMenu("File");
        file.setMnemonic('F');
        file.add(menuItem("Open model…", "Show an STL or PLY file in the 3D viewer",
                javax.swing.KeyStroke.getKeyStroke('O', ctrl), this::openModel));
        file.add(menuItem("Load recording…", "Load a saved turntable recording (turn-… folder) for the 360° scan tab",
                null, () -> turntable.loadRecording()));
        file.addSeparator();
        file.add(menuItem("Calibration…", "Camera calibration, and measuring or calibrating by clicking on the depth image",
                javax.swing.KeyStroke.getKeyStroke('K', ctrl), this::showCalibration));
        file.add(menuItem("Settings…", "Output folder, programs to open meshes with, FreeCAD",
                javax.swing.KeyStroke.getKeyStroke(java.awt.event.KeyEvent.VK_COMMA, ctrl), this::showSettings));
        file.addSeparator();
        file.add(menuItem("Quit", "Stop the scanner and close the application",
                javax.swing.KeyStroke.getKeyStroke('Q', ctrl), frame::dispose));

        var help = new javax.swing.JMenu("Help");
        help.setMnemonic('H');
        help.add(menuItem("User manual", "What the tabs, buttons and settings do",
                javax.swing.KeyStroke.getKeyStroke(java.awt.event.KeyEvent.VK_F1, 0), this::showManual));
        help.addSeparator();
        help.add(menuItem("About", "Version and scanner information", null, this::showAbout));

        bar.add(file);
        bar.add(help);
        return bar;
    }

    private static javax.swing.JMenuItem menuItem(String text, String tooltip, javax.swing.KeyStroke key, Runnable action) {
        var item = new javax.swing.JMenuItem(text);
        item.setToolTipText(tooltip);
        if (key != null) {
            item.setAccelerator(key);
        }
        item.addActionListener(_ -> action.run());
        return item;
    }

    /**
     * File > Calibration…: in its own window that does not block the main one, so the "click on the
     * depth image" tools keep working while it is open.
     */
    private void showCalibration() {
        if (calibrationDialog == null) {
            calibrationDialog = new javax.swing.JDialog(frame, "Calibration", false);
            calibrationDialog.add(calibrationPage);
            calibrationDialog.setSize(420, 600);
            calibrationDialog.setLocationRelativeTo(frame);
        }
        calibrationDialog.setVisible(true);
        calibrationDialog.toFront();
    }

    /** File > Settings…: the settings page in its own window (created once, kept). */
    private void showSettings() {
        if (settingsDialog == null) {
            settingsDialog = new javax.swing.JDialog(frame, "Settings", false);
            settingsDialog.add(settingsPage);
            settingsDialog.setSize(460, 640);
            settingsDialog.setLocationRelativeTo(frame);
        }
        settingsDialog.setVisible(true);
        settingsDialog.toFront();
    }

    /** Help > User manual: the bundled HTML manual; links in it jump to its sections. */
    private void showManual() {
        if (manualFrame == null) {
            var pane = new javax.swing.JEditorPane();
            pane.setEditable(false);
            try {
                pane.setPage(App.class.getResource("/scandium/manual.html"));
            } catch (IOException e) {
                pane.setContentType("text/plain");
                pane.setText("The user manual could not be loaded: " + e.getMessage());
            }
            pane.addHyperlinkListener(e -> {
                if (e.getEventType() == javax.swing.event.HyperlinkEvent.EventType.ACTIVATED && e.getURL() != null
                        && e.getURL().getRef() != null) {
                    pane.scrollToReference(e.getURL().getRef());
                }
            });
            manualFrame = new JFrame("Scandium Scanner – user manual");
            manualFrame.add(new JScrollPane(pane));
            manualFrame.setSize(760, 820);
            manualFrame.setLocationRelativeTo(frame);
        }
        manualFrame.setVisible(true);
        manualFrame.toFront();
    }

    /** Help > About: what the app is, plus system details for problem reports (with a copy button). */
    private void showAbout() {
        String details = systemDetails();
        var p = new JPanel(new BorderLayout(0, 8));
        // Swing's HTML puts no space between paragraphs: each gets a top margin (a blank line)
        String para = "<p style='margin-top:8px'>";
        p.add(new JLabel("<html><div style='width:360px'><h2>Scandium Scanner " + VERSION + "</h2>"
                + "<p>Desktop application for the Revopoint MINI 3D scanner on Linux: live depth and camera views, "
                + "single-view captures, 360° turntable scans, printable meshes and measuring in millimetres; "
                + "room scans with a Kinect for Xbox 360.</p>"
                + para + "When reporting a problem, please include the details below (Copy details).</p>"
                + para + "Copyright © 2026 Henrik Wetterström<br>"
                + "Free software under the GNU General Public License, version 3 or (at your option) any later "
                + "version. It comes with ABSOLUTELY NO WARRANTY; see https://www.gnu.org/licenses/ for the terms.</p>"
                + "<p style='margin-top:8px; font-size:smaller'>An independent project, not affiliated with or "
                + "endorsed by Revopoint or Microsoft. Revopoint, Revo Scan, Kinect and Xbox are trademarks of "
                + "their respective owners.</p></div></html>"),
                BorderLayout.NORTH);
        var text = new javax.swing.JTextArea(details);
        text.setEditable(false);
        text.setFont(new java.awt.Font(java.awt.Font.MONOSPACED, java.awt.Font.PLAIN, 12));
        text.setRows(details.split("\n").length);
        p.add(new JScrollPane(text), BorderLayout.CENTER);
        Object[] options = {"Copy details", "Close"};
        int choice = JOptionPane.showOptionDialog(frame, Dialogs.resizable(p), "About Scandium Scanner",
                JOptionPane.DEFAULT_OPTION,
                JOptionPane.INFORMATION_MESSAGE, null, options, options[1]);
        if (choice == 0) {
            java.awt.Toolkit.getDefaultToolkit().getSystemClipboard()
                    .setContents(new java.awt.datatransfer.StringSelection("Scandium Scanner " + VERSION + "\n" + details), null);
            status.setText("About details copied to the clipboard.");
        }
    }

    /** Plain-text system information for problem reports. */
    private String systemDetails() {
        var nodes = DeviceFinder.captureNodes();
        var depth = DeviceFinder.findDepth(nodes);
        var rgb = DeviceFinder.findRgb(nodes);
        Runtime rt = Runtime.getRuntime();
        var freecad = FreeCadMesher.findFreeCadCmd();
        var sb = new StringBuilder();
        java.util.function.BiConsumer<String, String> line = (k, v) -> sb.append(String.format("%-14s %s%n", k, v));
        line.accept("Java", System.getProperty("java.runtime.version") + " (" + System.getProperty("java.vendor") + ")");
        line.accept("JVM", System.getProperty("java.vm.name") + " " + System.getProperty("java.vm.version")
                + " (" + System.getProperty("java.vm.vendor") + ")");
        line.accept("Java home", System.getProperty("java.home"));
        line.accept("Heap", String.format("max %s, in use %s", MemoryGuard.formatBytes(rt.maxMemory()),
                MemoryGuard.formatBytes(rt.totalMemory() - rt.freeMemory())));
        line.accept("CPUs", String.valueOf(rt.availableProcessors()));
        line.accept("OS", System.getProperty("os.name") + " " + System.getProperty("os.version") + " ("
                + System.getProperty("os.arch") + ")");
        line.accept("Desktop", System.getenv().getOrDefault("XDG_SESSION_TYPE", "?") + ", "
                + System.getenv().getOrDefault("XDG_CURRENT_DESKTOP", "?") + ", look and feel "
                + UIManager.getLookAndFeel().getName());
        line.accept("ffmpeg", commandOutput("ffmpeg", "-version"));
        line.accept("Scanner", depth == null ? "not connected"
                : depth.name() + " at " + depth.device() + (rgb != null ? ", RGB at " + rgb.device() : ""));
        DeviceFinder.UsbInfo usb = depth == null ? null : DeviceFinder.usbInfo(depth.device());
        line.accept("USB", usb == null ? "-" : usb.toString());
        line.accept("Calibration", (cam.calibrated ? "measured MINI calibration" : "uncalibrated estimate")
                + String.format(Locale.ROOT, " (fx %.1f fy %.1f cx %.1f cy %.1f scale %.7f offset %.3f)",
                        cam.fx, cam.fy, cam.cx, cam.cy, cam.scale, cam.offset));
        line.accept("FreeCAD", freecad == null ? "not found" : String.join(" ", freecad));
        line.accept("Output folder", outDir.getText());
        return sb.toString().stripTrailing();
    }

    /** First line of a command's output, or "not found". */
    private static String commandOutput(String... cmd) {
        try {
            Process p = new ProcessBuilder(cmd).redirectErrorStream(true).start();
            String first;
            try (var r = new java.io.BufferedReader(new java.io.InputStreamReader(p.getInputStream()))) {
                first = r.readLine();
            }
            p.destroy();
            return first == null ? "?" : first;
        } catch (IOException _) {
            return "not found";
        }
    }

    /** Toolbar above the 3D viewer: standard views and measurement reset (open a model via File > Open model…). */
    private JComponent buildViewerToolbar() {
        // wraps onto more rows when the viewer is narrow instead of cutting buttons off
        var bar = new JPanel(new WrapLayout(FlowLayout.LEFT, 3, 2));
        String[][] views = {{"Fit", "fit"}, {"Front", "front"}, {"Back", "back"}, {"Left", "left"},
            {"Right", "right"}, {"Top", "top"}, {"Iso", "iso"}};
        for (String[] v : views) {
            var b = new JButton(v[0]);
            b.setToolTipText(v[1].equals("fit") ? "Fit the whole model into the view" : "Look at the model from the " + v[1]);
            b.addActionListener(_ -> {
                if (v[1].equals("fit")) {
                    cloudView.fit();
                } else {
                    cloudView.setView(v[1]);
                }
            });
            bar.add(b);
        }
        bar.add(javax.swing.Box.createHorizontalStrut(6));
        var clear = new JButton("Clear measurement");
        clear.setToolTipText("Remove the measured points (click two points on the model to measure)");
        clear.addActionListener(_ -> cloudView.clearMeasurement());
        bar.add(clear);
        return bar;
    }

    private void openModel() {
        var fc = new JFileChooser(outDir.getText());
        fc.setFileFilter(new javax.swing.filechooser.FileNameExtensionFilter("3D models (STL, PLY)", "stl", "ply"));
        if (fc.showOpenDialog(frame) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        showModelFile(fc.getSelectedFile().toPath());
    }

    /** Loads an STL/PLY in the background and shows it in the viewer (live 3D is switched off). */
    void showModelFile(Path file) {
        status.setText("Loading " + file.getFileName() + "…");
        var t = new Thread(() -> {
            try {
                scandium.view.TriMesh m = scandium.view.ModelIO.load(file);
                SwingUtilities.invokeLater(() -> {
                    live3d.setSelected(false);
                    cloudView.setModel(m, scandium.view.ModelViewer.Up.Z, file.getFileName().toString(), true);
                    if (!m.isPointCloud()) {
                        // the Open in FreeCAD / tool buttons of both scan tabs then work on this mesh
                        if (turntable != null) {
                            turntable.meshOpened(file);
                        }
                        if (roomScan != null) {
                            roomScan.meshOpened(file);
                        }
                    }
                    status.setText(String.format(Locale.ROOT, "Showing %s: %,d %s", file.getFileName(),
                            m.isPointCloud() ? m.vertexCount : m.triangleCount(), m.isPointCloud() ? "points" : "triangles"));
                });
            } catch (OutOfMemoryError e) {
                MemoryGuard.get().outOfMemory(e, "loading " + file.getFileName());
            } catch (IOException | RuntimeException e) {
                SwingUtilities.invokeLater(() -> JOptionPane.showMessageDialog(frame,
                        "Could not open " + file.getFileName() + ":\n" + e.getMessage(), "Error", JOptionPane.ERROR_MESSAGE));
            }
        }, "model-load");
        t.start();
    }

    /** The right-hand control panel: one tab per area, each tab scrolls on its own. */
    JComponent buildControls() {
        // ---- Scanner
        var g = new ButtonGroup();
        g.add(modeDepth);
        g.add(modeIr);
        startStop.addActionListener(_ -> toggleStream());
        rgbBox.addActionListener(_ -> restartIfRunning());
        var modes = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        modes.add(modeDepth);
        modes.add(modeIr);
        tip(startStop, "Start or stop streaming from the scanner");
        tip(modeDepth, "Stream the depth map (needed for capturing and turntable scans)");
        tip(modeIr, "Stream the two infrared camera images (for checking exposure and lighting)");
        tip(rgbBox, "Also stream the colour camera (shown in the RGB tab on the left)");
        tip(freezeBox, "Keep the current images on screen; the scanner keeps streaming");

        // ---- View
        cloudView.setShading(true);
        shading.addActionListener(_ -> cloudView.setShading(shading.isSelected()));
        var reset = new JButton("Reset 3D view");
        reset.addActionListener(_ -> cloudView.resetView());
        tip(autoRange, "Spread the depth colours over the depths actually in view; off: use the near/far clip range");
        tip(live3d, "Update the 3D viewer with every depth frame (switched off when a model or file is shown)");
        tip(shading, "Light and shade the 3D view; off: flat colours");
        tip(reset, "Turn the 3D view back to the default angle and fit the model");

        // ---- Capture
        var browse = new JButton("…");
        browse.addActionListener(_ -> chooseDir());
        tip(browse, "Choose the output folder");
        tip(outDir, "Folder where captures, recordings, models and meshes are saved");
        var dirRow = new JPanel(new BorderLayout(4, 0));
        dirRow.add(outDir, BorderLayout.CENTER);
        dirRow.add(browse, BorderLayout.EAST);
        var capture = new JButton("Capture this view");
        captureButton = capture;
        capture.setEnabled(false);
        capture.addActionListener(_ -> capture());
        tip(capture, "Save the current view: averaged depth (16-bit PNG and raw), point cloud, mesh, RGB/IR images");
        tip(meshBox, "Also save a triangle mesh made from the single depth view");

        // ---- Calibration tools (click on the depth image)
        setLength.setEnabled(false);
        setLength.addActionListener(_ -> calibrateFocal());
        clickAction.addActionListener(_ -> {
            measurePts.clear();
            depthView.setMarkers(measurePts, "");
            setLength.setEnabled(false);
        });
        tip(clickAction, "What a click on the depth image does: measure between two points, or calibrate the depth scale");
        tip(setLength, "After measuring something of known size: enter its real length to correct the focal length");

        // ---- Turntable
        turntable = new TurntablePanel(new TurntablePanel.Host(frame, cloudView,
                live3d::setSelected, status::setText,
                () -> num(nearMm), () -> num(farMm), () -> cam,
                c -> {
                    fxSpin.setValue(c.fx);
                    fySpin.setValue(c.fy);
                    applyCalibration(true);
                },
                () -> Path.of(outDir.getText()),
                () -> session.isRunning() && modeDepth.isSelected(), this::showModelFile, this::activeProfile));

        // ---- Room scan (Kinect)
        roomScan = new RoomScanPanel(new RoomScanPanel.Host(frame, cloudView, status::setText, kinectView,
                () -> imageTabs.setSelectedComponent(kinectView), () -> Path.of(outDir.getText()), this::showModelFile));

        // ---- Calibration parameters
        var apply = new JButton("Apply & save");
        apply.addActionListener(_ -> applyCalibration(true));
        tip(apply, "Use the values above and remember them for the next start");
        var defaults = new JButton("Defaults");
        defaults.addActionListener(_ -> {
            scaleSpin.setValue(CameraModel.DEFAULT_SCALE);
            fxSpin.setValue(CameraModel.DEFAULT_F);
            fySpin.setValue(CameraModel.DEFAULT_F);
            cxSpin.setValue(320.0);
            cySpin.setValue(200.0);
            cam.offset = 0;
            cam.calibrated = false;
            applyCalibration(true);
        });
        tip(defaults, "Rough uncalibrated estimates (not real millimetres)");
        scaleSpin.setEditor(new JSpinner.NumberEditor(scaleSpin, "0.0000000"));
        var mini = new JButton("Use MINI calibration");
        tip(mini, "Checkerboard calibration measured for this Revopoint MINI (real millimetres)");
        mini.addActionListener(_ -> {
            CameraModel m = CameraModel.revopointMiniCalibrated();
            scaleSpin.setValue(m.scale);
            fxSpin.setValue(m.fx);
            fySpin.setValue(m.fy);
            cxSpin.setValue(m.cx);
            cySpin.setValue(m.cy);
            cam.offset = m.offset;
            cam.calibrated = true;
            applyCalibration(true);
        });
        var calButtons = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        calButtons.add(apply);
        calButtons.add(defaults);
        var calButtons2 = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        calButtons2.add(mini);

        var tabs = new JTabbedPane();
        tip(scannerBox, "Which connected scanner to use; each scanner has its own profile with its own calibration");
        scannerBox.addActionListener(_ -> {
            if (!updatingScanners && scannerBox.getSelectedItem() instanceof DeviceFinder.Scanner sc) {
                selectScanner(sc);
            }
        });
        tabs.addTab("Scanner", null, page(new JLabel("Scanner"), scannerBox, startStop, modes, rgbBox, freezeBox,
                note("Switching mode makes the scanner reset on USB, which takes a few seconds.")),
                "Start the scanner and choose what it streams");
        tabs.addTab("View", null, page(autoRange,
                row("Near clip (mm)", nearMm, "Ignore depth closer than this (colours and 3D)"),
                row("Far clip (mm)", farMm, "Ignore depth farther than this (colours and 3D)"),
                row("3D point step", step, "Use every n-th pixel for the live 3D view (higher = faster, coarser)"),
                live3d, shading, reset), "Depth colours, clipping and the 3D view");
        tabs.addTab("Single view", null, page(
                note("<b>A snapshot from one direction:</b> saves what the scanner sees right now (only the "
                        + "side facing it). For a complete object all the way round, use the 360° scan tab."),
                row("Average frames", avgFrames, "Number of depth frames averaged into one capture (less noise)"),
                meshBox, capture,
                note("Saves a 16-bit depth PNG, raw depth, a PLY point cloud (and mesh), plus RGB/IR images and the "
                        + "calibration in use, in the output folder (File → Settings).")),
                "Save a snapshot of what the scanner sees right now, from one direction");
        turntable.setBorder(BorderFactory.createEmptyBorder());
        tabs.addTab("360° scan", null, page(turntable),
                "Scan an object all the way round on the turntable and build a complete 3D model");
        roomScan.setBorder(BorderFactory.createEmptyBorder());
        tabs.addTab("Room scan", null, page(roomScan),
                "Scan a room with a Kinect for Xbox 360 by sweeping it across the room");
        tip(profileName, "Name of this scanner's profile (shown in the scanner list); saved as you type");
        onEdit(profileName, () -> {
            ScannerProfile p = profile;
            if (p != null && !profileName.getText().isBlank() && !profileName.getText().equals(p.name)) {
                p.name = profileName.getText().trim();
                saveProfile();
                scannerBox.repaint();
            }
        });
        calibrationPage = page(
                header("Scanner profile"), row("Name", profileName, "Name of this scanner's profile"), profileInfo,
                header("Click on the depth image"), clickAction, setLength,
                note("Measure: click two points to get their 3D distance. Measure something of known size, then "
                        + "\"Set real length\" corrects the focal length.<br>Calibrate depth: click a point whose "
                        + "distance from the scanner you know."),
                header("Camera parameters"),
                row("Depth scale (mm/unit)", scaleSpin, "Millimetres per raw depth unit"),
                row("fx (px)", fxSpin, "Horizontal focal length of the depth camera in pixels"),
                row("fy (px)", fySpin, "Vertical focal length of the depth camera in pixels"),
                row("cx (px)", cxSpin, "Horizontal image position of the optical axis"),
                row("cy (px)", cySpin, "Vertical image position of the optical axis"),
                calButtons, calButtons2, turntable.useFocalButton(),
                note("Use MINI calibration: measured with a checkerboard, gives real millimetres. "
                        + "Defaults are rough estimates."));                       // shown by File > Calibration…
        settingsPage = buildSettingsPage(dirRow);                                 // shown by File > Settings…
        alignRowLabels(tabs);
        alignRowLabels(calibrationPage);
        return tabs;
    }

    /** One tab: the items stacked from the top, scrolling vertically when the window is short. */
    private static JComponent page(Component... items) {
        JPanel inner = new WidthTrackingPanel();
        inner.setLayout(new GridBagLayout());
        inner.setBorder(BorderFactory.createEmptyBorder(8, 8, 8, 8));
        var c = new GridBagConstraints();
        c.gridx = 0;
        c.weightx = 1;
        c.fill = GridBagConstraints.HORIZONTAL;
        c.anchor = GridBagConstraints.NORTHWEST;
        c.insets = new Insets(2, 0, 2, 0);
        for (Component item : items) {
            inner.add(item, c);
        }
        c.weighty = 1;
        inner.add(Box.createVerticalGlue(), c);
        JScrollPane sp = new JScrollPane(inner, javax.swing.ScrollPaneConstants.VERTICAL_SCROLLBAR_AS_NEEDED,
                javax.swing.ScrollPaneConstants.HORIZONTAL_SCROLLBAR_NEVER);
        sp.setBorder(BorderFactory.createEmptyBorder());
        sp.getVerticalScrollBar().setUnitIncrement(16);
        return sp;
    }

    /** Bold sub-heading with a thin line, separating areas within one tab. */
    private static JComponent header(String text) {
        var h = new JPanel(new BorderLayout(6, 0));
        var l = new JLabel(text);
        l.setFont(l.getFont().deriveFont(java.awt.Font.BOLD));
        h.add(l, BorderLayout.WEST);
        var line = new JPanel(new GridBagLayout());
        line.add(new javax.swing.JSeparator(), new GridBagConstraints(0, 0, 1, 1, 1, 0,
                GridBagConstraints.CENTER, GridBagConstraints.HORIZONTAL, new Insets(0, 0, 0, 0), 0, 0));
        h.add(line, BorderLayout.CENTER);
        h.setBorder(BorderFactory.createEmptyBorder(6, 0, 2, 0));
        return h;
    }

    /** Settings window: output folder, external viewer (e.g. f3d) and FreeCAD commands; saved on every edit. */
    private JComponent buildSettingsPage(JComponent dirRow) {
        AppSettings st = AppSettings.get();
        onEdit(outDir, () -> st.setOutputDir(outDir.getText().trim()));

        var toolRows = new ArrayList<Component>();
        for (int i = 0; i < AppSettings.TOOLS; i++) {
            final int slot = i;
            JTextField cmd = tip(new JTextField(st.toolCommand(i)),
                    "Command that opens a mesh in this program; {file} is replaced by the mesh path. Empty = no button");
            JTextField label = tip(new JTextField(st.toolLabel(i)),
                    "Text on this program's button in the 360° scan tab; empty = the program's name");
            Runnable save = () -> st.setTool(slot, cmd.getText(), label.getText());
            onEdit(cmd, save);
            onEdit(label, save);
            var labelRow = new JPanel(new BorderLayout(4, 0));
            labelRow.add(new JLabel("Button label"), BorderLayout.WEST);
            labelRow.add(label, BorderLayout.CENTER);
            var title = new JLabel("Program " + (i + 1) + " command");
            if (i > 0) {
                title.setBorder(BorderFactory.createEmptyBorder(6, 0, 0, 0));
            }
            toolRows.add(title);
            toolRows.add(cmd);
            toolRows.add(labelRow);
        }

        JTextField guiCmd = tip(new JTextField(st.freecadGuiCommand()),
                "Command that starts FreeCAD with a file; empty = detected automatically");
        JTextField headlessCmd = tip(new JTextField(st.freecadCmdCommand()),
                "Command that runs FreeCAD without a window (FreeCADCmd), used for meshing; empty = detected automatically");
        onEdit(guiCmd, () -> st.setFreecadGuiCommand(guiCmd.getText().trim()));
        onEdit(headlessCmd, () -> st.setFreecadCmdCommand(headlessCmd.getText().trim()));
        var guiDetected = FreeCadMesher.detectFreeCadGui();
        var cmdDetected = FreeCadMesher.detectFreeCadCmd();

        return page(
                header("Files"),
                new JLabel("Output folder"), dirRow,
                note("Captures, recordings, models and meshes are saved here."),
                header("Open with"),
                toolRows.get(0), toolRows.get(1), toolRows.get(2),
                toolRows.get(3), toolRows.get(4), toolRows.get(5),
                toolRows.get(6), toolRows.get(7), toolRows.get(8),
                note("Each program gets a button in the 360° scan tab that opens the saved STL. {file} is replaced "
                        + "by the mesh path (added at the end if missing), e.g. \"f3d {file}\" or "
                        + "\"flatpak run com.prusa3d.PrusaSlicer {file}\". PrusaSlicer and Cura were filled in from "
                        + "your application menu. An empty command removes the button."),
                header("FreeCAD"),
                new JLabel("Open meshes with"), guiCmd,
                note("Empty: " + (guiDetected == null ? "FreeCAD was not found" : String.join(" ", guiDetected))),
                new JLabel("Meshing (headless)"), headlessCmd,
                note("Empty: " + (cmdDetected == null ? "FreeCADCmd was not found" : String.join(" ", cmdDetected))));
    }

    /** Runs {@code action} on every edit of a text field. */
    private static void onEdit(JTextField f, Runnable action) {
        f.getDocument().addDocumentListener(new javax.swing.event.DocumentListener() {
            @Override
            public void insertUpdate(javax.swing.event.DocumentEvent e) {
                action.run();
            }

            @Override
            public void removeUpdate(javax.swing.event.DocumentEvent e) {
                action.run();
            }

            @Override
            public void changedUpdate(javax.swing.event.DocumentEvent e) {
                action.run();
            }
        });
    }

    private static <T extends JComponent> T tip(T c, String text) {
        c.setToolTipText(text);
        return c;
    }

    /** A labelled row with the same tooltip on label and field. */
    private static JPanel row(String label, JComponent field, String tooltip) {
        JPanel r = row(label, field);
        tip(field, tooltip);
        if (r.getClientProperty("rowLabel") instanceof JLabel l) {
            l.setToolTipText(tooltip);
        }
        if (field instanceof JSpinner sp && sp.getEditor() instanceof JSpinner.DefaultEditor ed) {
            ed.getTextField().setToolTipText(tooltip);
        }
        return r;
    }

    /** Gives every row label the same width so all input fields line up in one column. */
    private static void alignRowLabels(java.awt.Container root) {
        var labels = new ArrayList<JLabel>();
        collectRowLabels(root, labels);
        int w = labels.stream().mapToInt(l -> l.getPreferredSize().width).max().orElse(0);
        for (JLabel l : labels) {
            l.setPreferredSize(new Dimension(w, l.getPreferredSize().height));
        }
    }

    private static void collectRowLabels(java.awt.Container c, List<JLabel> out) {
        for (Component ch : c.getComponents()) {
            if (ch instanceof JComponent jc && jc.getClientProperty("rowLabel") instanceof JLabel l) {
                out.add(l);
            }
            if (ch instanceof java.awt.Container ct) {
                collectRowLabels(ct, out);
            }
        }
    }


    /** Label on the left, field filling the rest of the row; both may shrink with the panel. */
    private static JPanel row(String label, JComponent field) {
        var r = new JPanel(new GridBagLayout());
        var c = new GridBagConstraints();
        c.anchor = GridBagConstraints.WEST;
        c.insets = new Insets(0, 0, 0, 6);
        var l = new JLabel(label);
        r.putClientProperty("rowLabel", l);
        l.setMinimumSize(new Dimension(20, l.getPreferredSize().height));
        r.add(l, c);
        if (field instanceof JSpinner sp && sp.getEditor() instanceof JSpinner.DefaultEditor ed) {
            ed.getTextField().setColumns(6);
        }
        Dimension pref = field.getPreferredSize();
        field.setPreferredSize(new Dimension(80, pref.height));
        field.setMinimumSize(new Dimension(50, pref.height));
        c.gridx = 1;
        c.weightx = 1;
        c.fill = GridBagConstraints.HORIZONTAL;
        c.insets = new Insets(0, 0, 0, 0);
        r.add(field, c);
        return r;
    }

    /** Help text that wraps with the panel width; {@code <b>}…{@code </b>} is bold, {@code <br>} a line break. */
    private static WrapText note(String text) {
        return new WrapText(text.replace("<b>", "**").replace("</b>", "**").replace("<br>", "\n"));
    }

    private static JSpinner dspin(double value, double min, double max, double stepSize) {
        return new JSpinner(new SpinnerNumberModel(value, min, max, stepSize));
    }

    private static double num(JSpinner s) {
        return ((Number) s.getValue()).doubleValue();
    }

    private String findDeviceSummary() {
        var nodes = DeviceFinder.captureNodes();
        var d = DeviceFinder.findDepth(nodes);
        var r = DeviceFinder.findRgb(nodes);
        if (d == null) {
            return "Scanner not found. Plug in the Revopoint MINI, then press Start.";
        }
        return "Found depth camera " + d.device() + (r != null ? ", RGB camera " + r.device() : "")
                + ". Press Start.";
    }

    // ---------------------------------------------------------------- memory

    private void updateStorageLabel() {
        TurntablePanel tt = turntable;
        String s = tt == null ? "" : tt.storageSummary();
        storageLabel.setText(s);
        boolean disk = s.contains("disk");
        storageLabel.setForeground(disk ? new java.awt.Color(0xb06000) : UIManager.getColor("Label.foreground"));
        storageLabel.setToolTipText(disk && tt != null && tt.spoolFile() != null
                ? "Memory ran low, so recorded frames are being written to " + tt.spoolFile()
                : "Recorded frames are kept in memory");
    }

    /** Frees what the app can rebuild, reports level changes, and tells the user about OOMs once per episode. */
    private void installMemoryHandling() {
        MemoryGuard guard = MemoryGuard.get();
        guard.addReleaser(() -> {
            if (turntable != null) {
                turntable.spillToDisk(); // move recorded frames to disk, keep recording
            }
            synchronized (history) {
                history.clear();
            }
            latestCloud = null;
        });
        guard.addLevelListener(message -> SwingUtilities.invokeLater(() -> {
            status.setText(message);
            heapMonitor.refresh();
            MemoryGuard.Level level = guard.level();
            if (level == MemoryGuard.Level.OUT_OF_MEMORY) {
                live3d.setSelected(false); // the biggest per-frame allocation
            }
            if ((level == MemoryGuard.Level.OUT_OF_MEMORY || level == MemoryGuard.Level.CRITICAL)
                    && !memoryDialogShowing) {
                memoryDialogShowing = true;
                JOptionPane.showMessageDialog(frame, "<html><div style='width:360px'>" + message + "</div></html>",
                        level == MemoryGuard.Level.OUT_OF_MEMORY ? "Out of memory" : "Low memory",
                        JOptionPane.WARNING_MESSAGE);
                memoryDialogShowing = false;
            }
        }));
    }

    // ---------------------------------------------------------------- actions

    // ---------------------------------------------------------------- scanners and profiles

    /** Updates the scanner list (keeps the selection); picks the last used scanner on first sight. */
    private void refreshScanners() {
        List<DeviceFinder.Scanner> found = DeviceFinder.scanners();
        List<String> ids = found.stream().map(DeviceFinder.Scanner::id).toList();
        var shown = new ArrayList<String>();
        for (int i = 0; i < scannerBox.getItemCount(); i++) {
            shown.add(scannerBox.getItemAt(i).id());
        }
        if (ids.equals(shown) && (profile != null || found.isEmpty())) {
            return;
        }
        updatingScanners = true;
        try {
            scannerBox.removeAllItems();
            found.forEach(scannerBox::addItem);
        } finally {
            updatingScanners = false;
        }
        String want = profile != null ? profile.id : AppSettings.get().lastScanner();
        DeviceFinder.Scanner pick = found.stream().filter(s -> s.id().equals(want)).findFirst()
                .orElse(found.isEmpty() ? null : found.getFirst());
        if (pick != null) {
            scannerBox.setSelectedItem(pick);
            if (profile == null || !profile.id.equals(pick.id())) {
                selectScanner(pick);
            }
        } else if (profile == null && want != null) {
            ScannerProfile p = ScannerProfile.load(want); // nothing connected: show the last profile
            if (p != null) {
                useProfile(p);
            }
        }
        scannerBox.setRenderer(new javax.swing.DefaultListCellRenderer() {
            @Override
            public Component getListCellRendererComponent(javax.swing.JList<?> l, Object v, int i, boolean sel, boolean f) {
                String text = v instanceof DeviceFinder.Scanner sc ? displayName(sc) : "No scanner connected";
                return super.getListCellRendererComponent(l, text, i, sel, f);
            }
        });
    }

    private String displayName(DeviceFinder.Scanner sc) {
        ScannerProfile p = profile != null && profile.id.equals(sc.id()) ? profile : ScannerProfile.load(sc.id());
        return (p != null ? p.name : sc.usb().product()) + " (" + sc.usb().serial() + ")";
    }

    /** Switches to a connected scanner: loads or creates its profile and streams from it. */
    private void selectScanner(DeviceFinder.Scanner sc) {
        if (profile != null && profile.id.equals(sc.id()) && sc.id().equals(session.scanner())) {
            return;
        }
        ScannerProfile p = ScannerProfile.load(sc.id());
        boolean created = false;
        if (p == null) {
            p = ScannerProfile.forScanner(sc);
            if (cam.calibrated && profile == null && p.fromTemplate) {
                // first run with profiles: keep the calibration that was in use for this scanner
                p.camera.setFrom(cam);
                p.fromTemplate = false;
            }
            created = true;
        }
        useProfile(p);
        if (created) {
            saveProfile();
            status.setText("New scanner " + sc.usb().serial() + ": profile \"" + p.name + "\" created"
                    + (p.fromTemplate ? " from the " + p.model + " template. Calibrate it for best accuracy." : "."));
        }
        AppSettings.get().setLastScanner(sc.id());
        boolean wasRunning = session.isRunning();
        session.setScanner(sc.id());
        if (wasRunning) {
            restartIfRunning();
        }
    }

    /** Makes a profile the active one: its calibration becomes the one in use. */
    private void useProfile(ScannerProfile p) {
        profile = p;
        cam.setFrom(p.camera);
        scaleSpin.setValue(cam.scale);
        fxSpin.setValue(cam.fx);
        fySpin.setValue(cam.fy);
        cxSpin.setValue(cam.cx);
        cySpin.setValue(cam.cy);
        profileName.setText(p.name);
        profileInfo.setMarkup("**" + p.model + "**, USB " + p.vendorId + ":" + p.productId + ", serial " + p.serial
                + (p.fromTemplate ? "\nCalibration taken from the model template (measured on another unit)." : "")
                + "\nProfile file: " + ScannerProfile.directory().resolve(p.id + ".properties"));
        if (calibrationDialog != null) {
            calibrationDialog.setTitle("Calibration – " + p.name);
        }
    }

    private void saveProfile() {
        ScannerProfile p = profile;
        if (p == null) {
            return;
        }
        p.camera.setFrom(cam);
        try {
            p.save();
        } catch (IOException e) {
            status.setText("Could not save the scanner profile: " + e.getMessage());
        }
    }

    /** Profile of the scanner in use (for recordings), or null. */
    ScannerProfile activeProfile() {
        return profile;
    }

    private void toggleStream() {
        if (session.isRunning()) {
            session.stop();
            startStop.setText("Start");
        } else {
            session.start(modeIr.isSelected() ? ScannerSession.Mode.IR : ScannerSession.Mode.DEPTH,
                    rgbBox.isSelected());
            startStop.setText("Stop");
        }
    }

    private void restartIfRunning() {
        if (session.isRunning()) {
            session.start(modeIr.isSelected() ? ScannerSession.Mode.IR : ScannerSession.Mode.DEPTH,
                    rgbBox.isSelected());
        }
    }

    private void applyCalibration(boolean save) {
        cam.scale = num(scaleSpin);
        cam.fx = num(fxSpin);
        cam.fy = num(fySpin);
        cam.cx = num(cxSpin);
        cam.cy = num(cySpin);
        if (save) {
            saveProfile();
            status.setText(String.format(Locale.ROOT, "Calibration saved%s: scale=%.6f mm/unit fx=%.1f fy=%.1f",
                    profile == null ? "" : " for " + profile.name, cam.scale, cam.fx, cam.fy));
        }
        DepthFrame f = latestDepth;
        if (f != null) {
            latestCloud = PointCloud.fromDepth(f, cam, num(nearMm), num(farMm), (Integer) step.getValue(), false);
            cloudView.setCloud(latestCloud);
        }
        updateMeasureOverlay();
    }

    /** Median raw depth in a 5x5 window (ignores holes); 0 if nothing valid. */
    private static float sampleRaw(DepthFrame f, Point p) {
        float[] vals = new float[25];
        int n = 0;
        for (int dy = -2; dy <= 2; dy++) {
            for (int dx = -2; dx <= 2; dx++) {
                float v = f.at(p.x + dx, p.y + dy);
                if (v > 0) {
                    vals[n++] = v;
                }
            }
        }
        if (n == 0) {
            return 0;
        }
        java.util.Arrays.sort(vals, 0, n);
        return vals[n / 2];
    }

    private void onDepthHover(Point p, MouseEvent e) {
        DepthFrame f = latestDepth;
        if (p == null || f == null) {
            hover.setText(" ");
            return;
        }
        float raw = f.at(p.x, p.y);
        if (raw <= 0) {
            hover.setText(String.format("(%d, %d)  no depth", p.x, p.y));
            return;
        }
        double[] xyz = new double[3];
        cam.unproject(p.x, p.y, cam.mm(raw), xyz);
        hover.setText(String.format(Locale.ROOT, "(%d, %d)  raw %.0f  →  z = %.2f mm   x = %.2f  y = %.2f",
                p.x, p.y, raw, xyz[2], xyz[0], xyz[1]));
    }

    private void onDepthClick(Point p, MouseEvent e) {
        DepthFrame f = latestDepth;
        if (f == null) {
            return;
        }
        float raw = sampleRaw(f, p);
        if (raw <= 0) {
            status.setText("No depth at that point; click on a surface with data.");
            return;
        }
        if (clickAction.getSelectedIndex() == 1) {
            String answer = JOptionPane.showInputDialog(frame,
                    String.format(Locale.ROOT, "Raw depth value here: %.0f (currently %.2f mm).%n"
                            + "Enter the real distance from the scanner's front glass to this point, in mm:",
                            raw, cam.mm(raw)),
                    "Calibrate depth scale", JOptionPane.QUESTION_MESSAGE);
            if (answer == null || answer.isBlank()) {
                return;
            }
            try {
                double mm = Double.parseDouble(answer.trim().replace(',', '.'));
                scaleSpin.setValue(mm / raw);
                applyCalibration(true);
            } catch (NumberFormatException _) {
                JOptionPane.showMessageDialog(frame, "Not a number: " + answer);
            }
            return;
        }
        if (measurePts.size() >= 2) {
            measurePts.clear();
        }
        measurePts.add(p);
        setLength.setEnabled(measurePts.size() == 2);
        updateMeasureOverlay();
    }

    private double measuredLength(CameraModel model) {
        DepthFrame f = latestDepth;
        if (f == null || measurePts.size() < 2) {
            return Double.NaN;
        }
        var a = new double[3];
        var b = new double[3];
        Point pa = measurePts.get(0);
        Point pb = measurePts.get(1);
        float ra = sampleRaw(f, pa);
        float rb = sampleRaw(f, pb);
        if (ra <= 0 || rb <= 0) {
            return Double.NaN;
        }
        model.unproject(pa.x, pa.y, model.mm(ra), a);
        model.unproject(pb.x, pb.y, model.mm(rb), b);
        return Math.sqrt(Math.pow(a[0] - b[0], 2) + Math.pow(a[1] - b[1], 2) + Math.pow(a[2] - b[2], 2));
    }

    private void updateMeasureOverlay() {
        String text = "";
        if (measurePts.size() == 1) {
            text = "Click a second point";
        } else if (measurePts.size() == 2) {
            double d = measuredLength(cam);
            text = Double.isNaN(d) ? "No depth at one of the points" : String.format(Locale.ROOT, "Distance: %.2f mm", d);
        }
        depthView.setMarkers(measurePts, text);
    }

    /** Adjusts fx and fy (keeping their ratio) so the measured distance equals a known length. */
    private void calibrateFocal() {
        double current = measuredLength(cam);
        if (Double.isNaN(current)) {
            return;
        }
        String answer = JOptionPane.showInputDialog(frame,
                String.format(Locale.ROOT, "Measured: %.2f mm.%nEnter the real length between the two points, in mm:", current),
                "Calibrate focal length", JOptionPane.QUESTION_MESSAGE);
        if (answer == null || answer.isBlank()) {
            return;
        }
        double target;
        try {
            target = Double.parseDouble(answer.trim().replace(',', '.'));
        } catch (NumberFormatException _) {
            JOptionPane.showMessageDialog(frame, "Not a number: " + answer);
            return;
        }
        // Length decreases monotonically as focal length grows; bisect on a multiplier.
        var trial = new CameraModel();
        trial.scale = cam.scale;
        trial.cx = cam.cx;
        trial.cy = cam.cy;
        double lo = 0.1;
        double hi = 10;
        for (int i = 0; i < 60; i++) {
            double mid = Math.sqrt(lo * hi);
            trial.fx = cam.fx * mid;
            trial.fy = cam.fy * mid;
            if (measuredLength(trial) > target) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double k = Math.sqrt(lo * hi);
        trial.fx = cam.fx * k;
        if (Math.abs(measuredLength(trial) - target) > 0.01 * target) {
            JOptionPane.showMessageDialog(frame, "That length can't be reached by changing the focal length alone.\n"
                    + "Check the depth scale first (mostly depth difference between the points?).");
            return;
        }
        fxSpin.setValue(cam.fx * k);
        fySpin.setValue(cam.fy * k);
        applyCalibration(true);
    }

    private void chooseDir() {
        var fc = new JFileChooser(outDir.getText());
        fc.setFileSelectionMode(JFileChooser.DIRECTORIES_ONLY);
        if (fc.showOpenDialog(frame) == JFileChooser.APPROVE_OPTION) {
            outDir.setText(fc.getSelectedFile().getAbsolutePath());
        }
    }

    private void capture() {
        List<DepthFrame> frames;
        int n = (Integer) avgFrames.getValue();
        synchronized (history) {
            List<DepthFrame> all = new ArrayList<>(history);
            frames = all.subList(Math.max(0, all.size() - n), all.size());
        }
        byte[] ir = latestIr;
        BufferedImage rgb = latestRgb;
        if (frames.isEmpty() && ir == null && rgb == null) {
            JOptionPane.showMessageDialog(frame, "Nothing to capture yet. Start the scanner first.");
            return;
        }
        Path dir = Path.of(outDir.getText()).resolve(
                "scan-" + LocalDateTime.now().format(DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss")));
        double near = num(nearMm);
        double far = num(farMm);
        int stepVal = 1;
        boolean mesh = meshBox.isSelected();
        boolean depthMode = modeDepth.isSelected();
        status.setText("Saving capture…");
        Thread t = new Thread(() -> {
            try {
                Files.createDirectories(dir);
                StringBuilder saved = new StringBuilder();
                if (depthMode && !frames.isEmpty()) {
                    DepthFrame avg = DepthFrame.average(new ArrayList<>(frames));
                    writeDepth(avg, dir);
                    PointCloud pc = PointCloud.fromDepth(avg, cam, near, far, stepVal, false);
                    pc.writePly(dir.resolve("pointcloud.ply"));
                    saved.append(String.format("%,d points", pc.count));
                    if (mesh) {
                        PointCloud m = PointCloud.fromDepth(avg, cam, near, far, stepVal, true);
                        m.writePly(dir.resolve("mesh.ply"));
                        saved.append(String.format(", %,d triangles", m.triangles.length / 3));
                    }
                }
                if (!depthMode && ir != null) {
                    ImageIO.write(Colormap.grayImage(ir, 0, ScannerSession.W, ScannerSession.H), "png",
                            dir.resolve("ir_top.png").toFile());
                    ImageIO.write(Colormap.grayImage(ir, ScannerSession.W * ScannerSession.H,
                            ScannerSession.W, ScannerSession.H), "png", dir.resolve("ir_bottom.png").toFile());
                    saved.append(saved.isEmpty() ? "" : ", ").append("IR pair");
                }
                if (rgb != null) {
                    ImageIO.write(rgb, "jpg", dir.resolve("rgb.jpg").toFile());
                    saved.append(saved.isEmpty() ? "" : ", ").append("RGB");
                }
                Files.writeString(dir.resolve("calibration.json"), String.format(Locale.ROOT, CALIBRATION_JSON,
                        cam.scale, cam.fx, cam.fy, cam.cx, cam.cy, ScannerSession.W, ScannerSession.H,
                        frames.size(), near, far));
                String msg = "Saved " + saved + " to " + dir;
                SwingUtilities.invokeLater(() -> status.setText(msg));
            } catch (OutOfMemoryError oom) {
                MemoryGuard.get().outOfMemory(oom, "saving a capture");
                SwingUtilities.invokeLater(() -> status.setText("Capture failed: out of memory. Files in this folder may be incomplete: "
                        + dir));
            } catch (IOException | RuntimeException ex) {
                SwingUtilities.invokeLater(() -> {
                    status.setText("Capture failed: " + ex.getMessage());
                    JOptionPane.showMessageDialog(frame, "Capture failed:\n" + ex, "Error", JOptionPane.ERROR_MESSAGE);
                });
            }
        }, "capture");
        t.start();
    }

    /** 16-bit PNG of raw depth units (lossless) plus a little-endian raw dump. */
    private static void writeDepth(DepthFrame f, Path dir) throws IOException {
        var img = new BufferedImage(f.width(), f.height(), BufferedImage.TYPE_USHORT_GRAY);
        short[] dst = ((java.awt.image.DataBufferUShort) img.getRaster().getDataBuffer()).getData();
        var raw = new byte[f.raw().length * 2];
        for (int i = 0; i < dst.length; i++) {
            int v = Math.round(f.raw()[i]) & 0xffff;
            dst[i] = (short) v;
            raw[2 * i] = (byte) v;
            raw[2 * i + 1] = (byte) (v >> 8);
        }
        ImageIO.write(img, "png", dir.resolve("depth16.png").toFile());
        Files.write(dir.resolve("depth_640x400_u16le.raw"), raw);
    }
}
