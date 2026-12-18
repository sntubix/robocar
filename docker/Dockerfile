FROM docker.io/ros:lyrical

ARG DEBIAN_FRONTEND=noninteractive

# install tools and libraries
RUN apt-get update && apt-get install -y \
    vim git curl g++ gdb cmake clinfo vainfo nvtop ffmpeg v4l-utils \
    libssl-dev \
    nlohmann-json3-dev \
    libeigen3-dev \
    libboost-all-dev \
    libopencv-dev \
    libomp-dev \
    libpcap-dev \
    libxcb-cursor0 \
    libcairo2-dev \
    opencl-headers \
    ocl-icd-opencl-dev \
    intel-opencl-icd \
    intel-media-va-driver \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    libavcodec-dev \
    libmfx-gen-dev \
    qt6-base-dev

# install ROS2 components
RUN apt-get install -y \
    ros-$ROS_DISTRO-common-interfaces \
    ros-$ROS_DISTRO-pcl-ros \
    ros-$ROS_DISTRO-cv-bridge \
    ros-$ROS_DISTRO-image-transport-plugins \
    ros-$ROS_DISTRO-rviz2

# install python libraries with uv
RUN curl -LsSf https://astral.sh/uv/install.sh | sh
ENV PATH="/root/.local/bin:${PATH}"
RUN uv venv /venv
ENV PATH="/venv/bin:${PATH}"
RUN uv pip install catkin_pkg empy lark
RUN uv pip install aioquic cbor2 av PyQt6 PySDL2 ultralytics openvino

# install alpamayo
#RUN apt-get install -y nvidia-cuda-toolkit
#RUN git clone https://github.com/NVlabs/alpamayo1.5.git /alpamayo
#WORKDIR /alpamayo
#RUN uv pip install -e .

# install quiche
RUN apt-get install -y build-essential clang
WORKDIR /tmp
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y
ENV PATH="/root/.cargo/bin:${PATH}"
WORKDIR /opt
RUN git clone --recursive https://github.com/cloudflare/quiche
WORKDIR /opt/quiche
RUN cargo build --release --features ffi,pkg-config-meta,qlog
RUN mkdir -p /usr/local/lib/pkgconfig
RUN cp target/release/libquiche.a target/release/libquiche.so /usr/local/lib/ \
    && cp target/release/quiche.pc /usr/local/lib/pkgconfig/
RUN ldconfig

# trim image
RUN rm -rf /var/lib/apt/lists/* && rm -rf /tmp/*

USER ubuntu
WORKDIR /ws
ENTRYPOINT ["bash"]
