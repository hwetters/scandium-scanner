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
package scandium.kinect;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Kinect for Xbox 360 (model 1414) through libfreenect's synchronous API, called with the Foreign
 * Function &amp; Memory API. libfreenect runs its own USB thread; each call returns the newest frame.
 *
 * <p>Depth is requested in the "registered" format: millimetres, already re-projected onto the
 * colour camera, so depth pixel (u, v) and colour pixel (u, v) show the same point. The library
 * detaches the kernel's gspca_kinect driver while it uses the device.
 */
public final class Freenect implements AutoCloseable {

    public static final int W = 640;
    public static final int H = 480;

    /** Pinhole model of the colour camera (registered depth uses it too); typical Kinect values. */
    public static final double FX = 525.0;
    public static final double FY = 525.0;
    public static final double CX = 319.5;
    public static final double CY = 239.5;

    /** Accelerometer counts per g (libfreenect's FREENECT_COUNTS_PER_G). */
    public static final double COUNTS_PER_G = 819.0;

    public static final int LED_OFF = 0;
    public static final int LED_GREEN = 1;
    public static final int LED_RED = 2;
    public static final int LED_YELLOW = 3;
    public static final int LED_BLINK_GREEN = 4;

    private static final int DEPTH_REGISTERED = 4;
    private static final int VIDEO_RGB = 0;
    private static final String LIBRARY = "libfreenect_sync.so.0";

    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private static volatile Bindings bindings;

    private record Bindings(MethodHandle getDepth, MethodHandle getVideo, MethodHandle setTilt,
                            MethodHandle getTiltState, MethodHandle setLed, MethodHandle stop) {
    }

    /** One captured frame: depth in mm (0 = no depth), colour as RGB bytes, accelerometer in g. */
    @SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
    public record Frame(short[] depthMm, byte[] rgb, long nanos, double[] accel) {
    }

    private Freenect() {
    }

    /** Whether libfreenect is installed (it is loaded on first use). */
    public static boolean libraryAvailable() {
        try {
            bind();
            return true;
        } catch (Throwable _) {
            return false;
        }
    }

    /** Whether a Kinect camera (USB 045e:02ae) is connected, read from sysfs. */
    public static boolean connected() {
        try (var devs = Files.list(Path.of("/sys/bus/usb/devices"))) {
            return devs.anyMatch(d -> "045e".equals(read(d.resolve("idVendor")))
                    && "02ae".equals(read(d.resolve("idProduct"))));
        } catch (Exception _) {
            return false;
        }
    }

    /** USB serial number of the connected Kinect camera, or null. */
    public static String serial() {
        try (var devs = Files.list(Path.of("/sys/bus/usb/devices"))) {
            return devs.filter(d -> "045e".equals(read(d.resolve("idVendor")))
                    && "02ae".equals(read(d.resolve("idProduct")))).map(d -> read(d.resolve("serial")))
                    .filter(s -> s != null && !s.isBlank()).findFirst().orElse(null);
        } catch (Exception _) {
            return null;
        }
    }

    private static String read(Path p) {
        try {
            return Files.readString(p).trim();
        } catch (Exception _) {
            return null;
        }
    }

    private static Bindings bind() {
        Bindings b = bindings;
        if (b != null) {
            return b;
        }
        synchronized (Freenect.class) {
            if (bindings == null) {
                Linker l = Linker.nativeLinker();
                SymbolLookup lib = SymbolLookup.libraryLookup(LIBRARY, Arena.global());
                var getFrame = FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS,
                        ValueLayout.JAVA_INT, ValueLayout.JAVA_INT);
                bindings = new Bindings(
                        l.downcallHandle(lib.find("freenect_sync_get_depth").orElseThrow(), getFrame),
                        l.downcallHandle(lib.find("freenect_sync_get_video").orElseThrow(), getFrame),
                        l.downcallHandle(lib.find("freenect_sync_set_tilt_degs").orElseThrow(),
                                FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.JAVA_INT, ValueLayout.JAVA_INT)),
                        l.downcallHandle(lib.find("freenect_sync_get_tilt_state").orElseThrow(),
                                FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.JAVA_INT)),
                        l.downcallHandle(lib.find("freenect_sync_set_led").orElseThrow(),
                                FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.JAVA_INT, ValueLayout.JAVA_INT)),
                        l.downcallHandle(lib.find("freenect_sync_stop").orElseThrow(), FunctionDescriptor.ofVoid()));
            }
            return bindings;
        }
    }

    /** Starts using the first Kinect; throws if the library or the device is missing. */
    public static Freenect open() {
        bind();
        Freenect f = new Freenect();
        f.grab(); // starts the streams; fails here if the device cannot be opened
        return f;
    }

    /**
     * The next depth frame and the newest colour frame. Blocks until a new depth frame arrives
     * (30 per second). Depth and colour are captured independently, at most one frame apart.
     */
    public Frame grab() {
        Bindings b = bind();
        try (Arena a = Arena.ofConfined()) {
            MemorySegment ptr = a.allocate(ValueLayout.ADDRESS);
            MemorySegment ts = a.allocate(ValueLayout.JAVA_INT);
            int r = (int) b.getDepth().invokeExact(ptr, ts, 0, DEPTH_REGISTERED);
            if (r != 0) {
                throw new IllegalStateException("No Kinect depth (is it connected and powered?)");
            }
            long nanos = System.nanoTime();
            short[] depth = ptr.get(ValueLayout.ADDRESS, 0).reinterpret((long) W * H * 2)
                    .toArray(ValueLayout.JAVA_SHORT);
            r = (int) b.getVideo().invokeExact(ptr, ts, 0, VIDEO_RGB);
            if (r != 0) {
                throw new IllegalStateException("No Kinect colour image");
            }
            byte[] rgb = ptr.get(ValueLayout.ADDRESS, 0).reinterpret((long) W * H * 3).toArray(ValueLayout.JAVA_BYTE);
            return new Frame(depth, rgb, nanos, accel(a));
        } catch (RuntimeException e) {
            throw e;
        } catch (Throwable e) {
            throw new IllegalStateException(e);
        }
    }

    /** Accelerometer in g, in the Kinect's axes; null if unavailable. */
    private double[] accel(Arena a) throws Throwable {
        MemorySegment ptr = a.allocate(ValueLayout.ADDRESS);
        if ((int) bind().getTiltState().invokeExact(ptr, 0) != 0) {
            return null;
        }
        MemorySegment s = ptr.get(ValueLayout.ADDRESS, 0).reinterpret(16);
        // the state lives inside libfreenect's device struct: nothing to free
        return new double[]{s.get(ValueLayout.JAVA_SHORT, 0) / COUNTS_PER_G, s.get(ValueLayout.JAVA_SHORT, 2) / COUNTS_PER_G,
                s.get(ValueLayout.JAVA_SHORT, 4) / COUNTS_PER_G};
    }

    /**
     * Tilts the Kinect head (-27..+27 degrees relative to gravity).
     *
     * @return libfreenect's result: 0 when done, negative on failure
     */
    public int tilt(int degrees) {
        try {
            return (int) bind().setTilt().invokeExact(Math.clamp(degrees, -27, 27), 0);
        } catch (Throwable e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Sets the Kinect's light (one of the LED_ constants).
     *
     * @return libfreenect's result: 0 when done, negative on failure
     */
    public int led(int option) {
        try {
            return (int) bind().setLed().invokeExact(option, 0);
        } catch (Throwable e) {
            throw new IllegalStateException(e);
        }
    }

    /** Stops the streams and releases the device. */
    @Override
    public void close() {
        try {
            led(LED_GREEN);
            bind().stop().invokeExact();
        } catch (Throwable _) {
            // closing anyway
        }
    }
}
