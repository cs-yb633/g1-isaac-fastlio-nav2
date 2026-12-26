FROM nvgear/gr00t_wbc:latest
USER root
SHELL ["/bin/bash", "-ec"]
RUN --mount=type=bind,source=artifacts,target=/tmp/g1nav-packages,readonly \
    cd /tmp/g1nav-packages && sha256sum -c SHA256SUMS && \
    awk '{print "./"$2}' SHA256SUMS | xargs env DEBIAN_FRONTEND=noninteractive apt-get -o Dir::Etc::SourceList=/dev/null -o Dir::Etc::SourceParts=- --no-install-recommends -y install && \
    cp SHA256SUMS /opt/g1nav-apt-SHA256SUMS && dpkg --audit
ENV ROS_LOCALHOST_ONLY=1
