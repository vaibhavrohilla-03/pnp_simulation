FROM ubuntu:noble

# Defaults only; devcontainer updateRemoteUserUID remaps these to the host user.
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=$USER_UID
ARG MUJOCO_VERSION=3.14.0
ARG MUJOCO_SHA256=326f0da78a7767cc18fab7205c993a771b5f19eda913648f958ee3f625240944

ENV DEBIAN_FRONTEND=noninteractive

RUN if getent passwd "$USER_UID" >/dev/null; then userdel -r "$(getent passwd "$USER_UID" | cut -d: -f1)"; fi \
    && gid_group=$(getent group "$USER_GID" | cut -d: -f1) \
    && if [ -n "$gid_group" ] && [ "$gid_group" != "$USERNAME" ]; then groupmod -n "$USERNAME" "$gid_group"; \
       elif [ -z "$gid_group" ]; then groupadd --gid "$USER_GID" "$USERNAME"; fi \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && (getent group video || groupadd video) \
    && (getent group render || groupadd render) \
    && usermod -aG video,render $USERNAME \
    && apt-get update \
    && apt-get install -y --no-install-recommends sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    pkg-config \
    python3-pip \
    mesa-utils \
    clangd \
    wget \
    tar \
    ca-certificates \
    libgl1-mesa-dev \
    libegl1-mesa-dev \
    libglu1-mesa-dev \
    libx11-dev \
    libxrandr-dev \
    libxinerama-dev \
    libxcursor-dev \
    libxi-dev \
    libxext-dev \
    libwayland-dev \
    libxkbcommon-dev \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /usr/local/lib/cmake \
    && wget https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz -O /tmp/mujoco.tar.gz \
    && echo "${MUJOCO_SHA256}  /tmp/mujoco.tar.gz" | sha256sum -c - \
    && tar -xzf /tmp/mujoco.tar.gz -C /opt \
    && chmod -R 755 /opt/mujoco-${MUJOCO_VERSION} \
    && rm /tmp/mujoco.tar.gz \
    && ln -s /opt/mujoco-${MUJOCO_VERSION} /opt/mujoco \
    && find /opt/mujoco/lib -maxdepth 1 -type f -exec ln -s {} /usr/local/lib/ \; \
    && ln -s /opt/mujoco/lib/cmake/mujoco /usr/local/lib/cmake/mujoco \
    && echo "/opt/mujoco/lib" > /etc/ld.so.conf.d/mujoco.conf \
    && ldconfig

ENV MUJOCO_DIR=/opt/mujoco
ENV mujoco_DIR=/opt/mujoco/lib/cmake/mujoco


ENV SHELL=/bin/bash


RUN echo "export XDG_RUNTIME_DIR=/tmp/runtime-root" >> /home/$USERNAME/.bashrc


RUN mkdir -p /tmp/runtime-root && chmod 0700 /tmp/runtime-root && chown -R $USERNAME:$USER_GID /tmp/runtime-root
WORKDIR /home/$USERNAME
USER $USERNAME
CMD ["/bin/bash"]
