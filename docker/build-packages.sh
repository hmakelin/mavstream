#!/bin/sh
set -eu

for arch in amd64 arm64; do
    workdir=$(mktemp -d)
    cp -a /src/. "$workdir/"
    (
        cd "$workdir"
        if [ "$arch" = arm64 ]; then
            DEB_BUILD_OPTIONS="${DEB_BUILD_OPTIONS:+$DEB_BUILD_OPTIONS }nocheck" \
                dpkg-buildpackage -aarm64 -us -uc -b
        else
            dpkg-buildpackage -us -uc -b
        fi
    )
    cp "$workdir"/../*.deb /out/
    rm -rf "$workdir"

    if [ "$arch" = amd64 ]; then
        apt-get update -qq
        apt-get remove -y libcurl4-openssl-dev libjson-c-dev libgstreamer-plugins-base1.0-dev libgstreamer1.0-dev libopencv-dev
        apt-get install -y --no-install-recommends \
            libcurl4-openssl-dev:arm64 libjson-c-dev:arm64 \
            libgstreamer-plugins-base1.0-dev:arm64 libgstreamer1.0-dev:arm64 libopencv-dev:arm64
    fi
done