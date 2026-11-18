FROM nvidia/cuda:12.4.1-base-ubuntu22.04
LABEL description="CatSwarm PX4 SITL + Gazebo Harmonic (alternative to the Gazebo Classic image)"

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8
ENV TZ=UTC
ENV QT_X11_NO_MITSHM=1
ENV PIP_BREAK_SYSTEM_PACKAGES=1

RUN apt-get update && apt-get -y --no-install-recommends install \
		ca-certificates curl git gnupg lsb-release sudo tzdata wget \
	&& rm -rf /var/lib/apt/lists/*

# Same path as the Classic image so the host launchers can share mount targets.
ARG PX4_TAG=v1.17.0
RUN git clone --branch ${PX4_TAG} --depth 1 --recurse-submodules --shallow-submodules \
		https://github.com/PX4/PX4-Autopilot.git /home/valentin/PX4-Autopilot

# PX4's own bootstrap: installs gz-harmonic on Ubuntu 22.04 (see Tools/setup/ubuntu.sh).
RUN cd /home/valentin/PX4-Autopilot && ./Tools/setup/ubuntu.sh --no-nuttx \
	&& rm -rf /var/lib/apt/lists/*

# gz python bindings (camera + spawn helpers), OpenCV for JPEG, mavlink for checks.
RUN apt-get update && apt-get -y --no-install-recommends install \
		libgz-transport13-dev python3-gz-transport13 python3-gz-msgs10 \
		python3-opencv python3-numpy mesa-utils tmux mc \
	&& python3 -m pip install pymavlink \
	&& rm -rf /var/lib/apt/lists/*

ENV MAKEFLAGS=-j8
WORKDIR /home/valentin/PX4-Autopilot
RUN LANG=C.UTF-8 LC_ALL=C.UTF-8 make px4_sitl_default \
	&& ninja -C build/px4_sitl_default px4

# apt's OpenCV is built against numpy 1.x; PX4's pip requirements pull numpy 2.x.
# Kept after the PX4 build so changing it does not recompile PX4.
RUN python3 -m pip install "numpy<2"

# The CUDA base image only registers Mesa's EGL vendor, so the headless gz server (sensor
# rendering) fell back to software GL at ~25% real time. The NVIDIA libs are injected at run time.
RUN mkdir -p /usr/share/glvnd/egl_vendor.d \
	&& printf '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}\n' \
		> /usr/share/glvnd/egl_vendor.d/10_nvidia.json

ENV PX4_HOME=/home/valentin/PX4-Autopilot
CMD ["/bin/bash"]
