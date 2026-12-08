# Builds for the host's arch (amd64 on most machines, arm64 on Apple Silicon).
# The aarch64 cross toolchain lets us build the car binary from either.
FROM ubuntu:22.04 as dev-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y \
    gcc-aarch64-linux-gnu \
    g++-aarch64-linux-gnu \
    binutils-aarch64-linux-gnu \
    make \
    cmake \
    clangd \
    build-essential \
    git \
    wget \
    curl \
    vim \
    pkg-config \
    python3 \
    python3-pip \
    python3-setuptools \
    python3-venv \
    && apt-get clean

RUN wget -q "https://github.com/foxglove/mcap/releases/download/releases%2Fmcap-cli%2Fv0.3.0/mcap-linux-$(dpkg --print-architecture)" -O /usr/local/bin/mcap \
    && chmod +x /usr/local/bin/mcap \
    && mcap --version

# Jetson sysroot for --jetson builds, matching the car (JetPack 6.0 / L4T R36.3):
# CUDA 12.2 runtime + headers and the ZED SDK 4.2 headers / libsl_zed.so
ARG NV_REPO=https://repo.download.nvidia.com/jetson/common/pool/main
ARG CUDA=12-2_12.2.140-1
ARG ZED_SDK_URL=https://download.stereolabs.com/zedsdk/4.2/l4t36.3/jetsons

ENV JETSON_SYSROOT=/opt/jetson-sysroot

RUN apt-get update && apt-get install -y zstd && apt-get clean

WORKDIR /tmp/jetson
RUN wget -q ${NV_REPO}/c/cuda-cudart/cuda-cudart-${CUDA}_arm64.deb \
    && wget -q ${NV_REPO}/c/cuda-cudart/cuda-cudart-dev-${CUDA}_arm64.deb \
    && wget -q ${NV_REPO}/c/cuda-cudart/cuda-driver-dev-${CUDA}_arm64.deb \
    && wget -q ${NV_REPO}/c/cuda-nvcc/cuda-crt-${CUDA}_arm64.deb \
    && mkdir -p ${JETSON_SYSROOT} \
    && for deb in *.deb; do dpkg-deb -x "$deb" ${JETSON_SYSROOT}; done \
    && wget -q -O zed.run ${ZED_SDK_URL} \
    && sh zed.run --noexec --target zed > /dev/null \
    && mkdir -p ${JETSON_SYSROOT}/usr/local/zed \
    && cp -r zed/include zed/lib ${JETSON_SYSROOT}/usr/local/zed/ \
    && rm -rf /tmp/jetson \
        ${JETSON_SYSROOT}/usr/share/doc \
        ${JETSON_SYSROOT}/usr/local/cuda-*/bin

WORKDIR /

CMD ["/bin/bash"]
