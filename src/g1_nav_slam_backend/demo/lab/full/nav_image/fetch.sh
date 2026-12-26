#!/usr/bin/env bash
set -euo pipefail
[[ -f /.dockerenv && -f /src/packages.txt && -d /out ]] || { echo "Use download.sh in Docker"; exit 1; }
export DEBIAN_FRONTEND=noninteractive
mkdir -p /out/debs
chmod 755 /out/debs
rm -f /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources
cat >/etc/apt/sources.list <<LIST
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ubuntu jammy main universe
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ubuntu jammy-updates main universe
deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ubuntu jammy-security main universe
deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.ustc.edu.cn/ros2/ubuntu jammy main
LIST
apt-get -o Acquire::Retries=2 -o Acquire::https::Timeout=15 -o APT::Update::Error-Mode=any update
apt-get --print-uris --no-install-recommends --yes install $(cat /src/packages.txt) | tee /out/uris.txt
python3 /src/fetch.py
chown -R "$OUT_UID:$OUT_GID" /out
