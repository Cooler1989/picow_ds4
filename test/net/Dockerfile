# For scripts/test-net.sh
FROM debian:trixie-slim
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
    gcc libc6-dev python3 curl iproute2 udhcpc \
 && rm -rf /var/lib/apt/lists/*
