#!/bin/sh
# Scandium Scanner - 3D scanning on Linux with the Revopoint MINI and the Kinect for Xbox 360
# Copyright (C) 2026 Henrik Wetterström
#
# This program is free software: you can redistribute it and/or modify it under the terms of the
# GNU General Public License as published by the Free Software Foundation, either version 3 of the
# License, or (at your option) any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
# even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
# General Public License for more details.
#
# You should have received a copy of the GNU General Public License along with this program. If not,
# see <https://www.gnu.org/licenses/>.
#
# SPDX-License-Identifier: GPL-3.0-or-later

# Build (if needed) and start the Revopoint MINI scanner GUI.
#  - G1 (Java's default GC): measured ~20% faster than ZGC for building 360° models.
#  - Compact object headers (Java 25): less memory per object.
#  - Native access: direct V4L2 capture uses the Foreign Function & Memory API.
# Heap defaults to 16 GB; for large 360° or room models give it more, e.g. JAVA_OPTS="-Xmx64g" ./run.sh
cd "$(dirname "$0")"
[ -f target/scandium.jar ] || mvn -q -B package || exit 1
exec java -XX:+UseCompactObjectHeaders --enable-native-access=ALL-UNNAMED \
    ${JAVA_OPTS:--Xmx16g} -jar target/scandium.jar "$@"
