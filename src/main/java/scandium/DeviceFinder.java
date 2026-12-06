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
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Stream;

/** Finds the Revopoint (Chishine "ZXProduct") V4L2 nodes via sysfs. */
public final class DeviceFinder {

    public record VideoNode(String device, String name) {
        @Override
        public String toString() {
            return device + "  (" + name + ")";
        }
    }

    private DeviceFinder() {
    }

    /** All capture-capable V4L2 nodes (sysfs index 0), sorted by device path. */
    public static List<VideoNode> captureNodes() {
        var result = new ArrayList<VideoNode>();
        Path base = Path.of("/sys/class/video4linux");
        if (!Files.isDirectory(base)) {
            return result;
        }
        try (Stream<Path> s = Files.list(base)) {
            s.sorted(Comparator.comparingInt(DeviceFinder::nodeNumber)).forEach(p -> {
                String name = read(p.resolve("name"));
                String index = read(p.resolve("index"));
                if ("0".equals(index)) {
                    result.add(new VideoNode("/dev/" + p.getFileName(), name));
                }
            });
        } catch (IOException _) {
            // ignore; empty list
        }
        return result;
    }

    /** USB vendor and product id of the Revopoint MINI (Rockchip chip, "Chishine3d ZXProduct"). */
    public static final String VENDOR_ID = "2207";
    public static final String PRODUCT_ID = "110c";

    /** USB identity of the device behind a video node, read from sysfs. */
    public record UsbInfo(String vendorId, String productId, String manufacturer, String product, String serial,
                          String release, String speedMbps, String usbVersion) {
        public boolean isRevopointMini() {
            return VENDOR_ID.equalsIgnoreCase(vendorId) && PRODUCT_ID.equalsIgnoreCase(productId);
        }

        @Override
        public String toString() {
            return vendorId + ":" + productId + " " + manufacturer + " " + product + ", serial " + serial
                    + ", firmware " + release + ", USB " + usbVersion.strip() + " " + speedMbps + " Mbit/s";
        }
    }

    /** USB information for a video node such as /dev/video0, or null if it is not a USB device. */
    public static UsbInfo usbInfo(String device) {
        Path node = Path.of("/sys/class/video4linux", Path.of(device).getFileName().toString(), "device");
        try {
            Path usb = node.toRealPath().getParent(); // the interface's parent is the USB device
            if (usb == null || !Files.exists(usb.resolve("idVendor"))) {
                return null;
            }
            String bcd = read(usb.resolve("bcdDevice"));
            String release = bcd.length() == 4
                    ? Integer.parseInt(bcd.substring(0, 2)) + "." + bcd.substring(2) : bcd;
            return new UsbInfo(read(usb.resolve("idVendor")), read(usb.resolve("idProduct")),
                    read(usb.resolve("manufacturer")), read(usb.resolve("product")), read(usb.resolve("serial")),
                    release, read(usb.resolve("speed")), read(usb.resolve("version")));
        } catch (IOException | RuntimeException _) {
            return null;
        }
    }

    /**
     * The depth camera node: a node of the Revopoint USB device (2207:110c) whose name says "Depth",
     * else any node named "DepthCam" (in case the USB ids differ).
     */
    public static VideoNode findDepth(List<VideoNode> nodes) {
        for (VideoNode n : nodes) {
            UsbInfo u = usbInfo(n.device());
            if (u != null && u.isRevopointMini() && n.name().contains("Depth")) {
                return n;
            }
        }
        return nodes.stream().filter(n -> n.name().contains("DepthCam")).findFirst().orElse(null);
    }

    /** The colour camera node, found like {@link #findDepth} ("RGB" in the name). */
    public static VideoNode findRgb(List<VideoNode> nodes) {
        for (VideoNode n : nodes) {
            UsbInfo u = usbInfo(n.device());
            if (u != null && u.isRevopointMini() && n.name().contains("RGB")) {
                return n;
            }
        }
        return nodes.stream().filter(n -> n.name().contains("RGBCam")).findFirst().orElse(null);
    }

    /**
     * A connected scanner: one USB device with its depth (and colour) video nodes. The id is
     * stable across reconnects (vendor-product-serial) while /dev/videoN numbers may change.
     */
    public record Scanner(String id, UsbInfo usb, VideoNode depth, VideoNode rgb) {
        public String label() {
            return usb.product() + " (" + usb.serial() + ")";
        }
    }

    /** Stable id of a USB device, usable as a file name: vendor-product-serial. */
    public static String idOf(UsbInfo u) {
        String serial = u.serial().isBlank() ? "noserial" : u.serial();
        return (u.vendorId() + "-" + u.productId() + "-" + serial).replaceAll("[^A-Za-z0-9._-]", "_");
    }

    /** All connected scanners with a depth camera, grouped by USB device, sorted by id. */
    public static List<Scanner> scanners() {
        var byDevice = new java.util.TreeMap<String, VideoNode[]>();
        var info = new java.util.HashMap<String, UsbInfo>();
        for (VideoNode n : captureNodes()) {
            UsbInfo u = usbInfo(n.device());
            if (u == null) {
                continue;
            }
            String id = idOf(u);
            info.put(id, u);
            VideoNode[] pair = byDevice.computeIfAbsent(id, _ -> new VideoNode[2]);
            if (n.name().contains("Depth") && pair[0] == null) {
                pair[0] = n;
            } else if (n.name().contains("RGB") && pair[1] == null) {
                pair[1] = n;
            }
        }
        var out = new ArrayList<Scanner>();
        byDevice.forEach((id, pair) -> {
            if (pair[0] != null) {
                out.add(new Scanner(id, info.get(id), pair[0], pair[1]));
            }
        });
        return out;
    }

    /** The connected scanner with this id, or the first one if id is null; null if none. */
    public static Scanner findScanner(String id) {
        List<Scanner> all = scanners();
        if (id == null) {
            return all.isEmpty() ? null : all.getFirst();
        }
        return all.stream().filter(s -> s.id().equals(id)).findFirst().orElse(null);
    }

    private static int nodeNumber(Path p) {
        String n = p.getFileName().toString().replaceAll("\\D", "");
        return n.isEmpty() ? 0 : Integer.parseInt(n);
    }

    private static String read(Path p) {
        try {
            return Files.readString(p).trim();
        } catch (IOException _) {
            return "";
        }
    }
}
