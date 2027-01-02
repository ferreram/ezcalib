# Usage: see the Docker section of README.md

###########
## Build ##
###########

FROM ubuntu:24.04 AS build

# Ubuntu 24.04 provides Ceres 2.2.0, the version that build.sh builds from source
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      ca-certificates \
      cmake \
      git \
      libceres-dev \
      libeigen3-dev \
      libopencv-dev \
      qtbase5-dev \
    && rm -rf /var/lib/apt/lists/*

# Sophus is header-only
RUN git clone https://github.com/strasdat/Sophus /tmp/Sophus \
    && cd /tmp/Sophus \
    && git checkout d0b7315a0d90fc6143defa54596a3a95d9fa10ec \
    && cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SOPHUS_TESTS=OFF \
    && cmake --install build \
    && rm -rf /tmp/Sophus

# Same commit as in build.sh: v3 is not released yet
RUN git clone https://github.com/PoseLib/PoseLib /tmp/PoseLib \
    && cd /tmp/PoseLib \
    && git checkout 6a636b1d84273d5e3ba97676463476569611572a \
    && cmake -B build -DCMAKE_BUILD_TYPE=Release -DWERROR=OFF \
    && cmake --build build -j"$(nproc)" \
    && cmake --install build \
    && rm -rf /tmp/PoseLib

COPY . /ezcalib
RUN cmake -S /ezcalib -B /ezcalib/build -DBUILD_TESTING=OFF \
    && cmake --build /ezcalib/build -j"$(nproc)" \
    && strip /ezcalib/build/ezcalib /ezcalib/build/ezcalib_gui

#########
## Run ##
#########

FROM ubuntu:24.04

RUN apt-get update && apt-get install -y --no-install-recommends \
      libceres4t64 \
      libgomp1 \
      libopencv-calib3d406t64 \
      libopencv-core406t64 \
      libopencv-highgui406t64 \
      libopencv-imgcodecs406t64 \
      libopencv-imgproc406t64 \
      libqt5widgets5t64 \
      python3 \
    && rm -rf /var/lib/apt/lists/*

# The GUI runs the ezcalib executable located in its own folder
COPY --from=build /ezcalib/build/ezcalib /ezcalib/build/ezcalib_gui /usr/local/bin/

# Scripts for the ROS bags. Their Python packages are installed now rather than in each new container,
# in a cache that any user can write, as required by uv
COPY --from=ghcr.io/astral-sh/uv:0.11.32 /uv /usr/local/bin/
COPY scripts /usr/local/share/ezcalib/scripts
ENV UV_CACHE_DIR=/opt/uv_cache UV_PYTHON_DOWNLOADS=never
RUN uv run --script /usr/local/share/ezcalib/scripts/extract_ros1_bag.py --help \
    && uv run --script /usr/local/share/ezcalib/scripts/extract_ros2_bag.py --help \
    && chmod -R a+rwX "$UV_CACHE_DIR"

# The X server of the host can not access the shared memory of the container
ENV QT_X11_NO_MITSHM=1

WORKDIR /data

ENTRYPOINT ["ezcalib"]
