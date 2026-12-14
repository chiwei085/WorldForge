# The CI build environment: mcpp, its toolchains and the compiled third-party stack (OpenCV, PCL,
# RTAB-Map, Boost), so that a CI run compiles WorldForge only. Rebuilt when what defines it changes (see .github/workflows/ci.yml); build context: the repository root.
FROM ubuntu:24.04
ARG MCPP_VERSION=2026.11.27.1
ENV DEBIAN_FRONTEND=noninteractive XLINGS_NON_INTERACTIVE=1 HOME=/root
RUN apt-get update && \
    apt-get install -y --no-install-recommends ca-certificates clang-format cmake curl file git libstdc++-13-dev \
        ninja-build patch python3 python3-venv unzip xz-utils && \
    rm -rf /var/lib/apt/lists/*

# libstdc++-13-dev: mcpp links -lgcc and -lstdc++ from the host's GCC directory, as on a developer machine.
# As mcpp's README installs it: xlings, then mcpp through xlings.
# One layer: xlings replaces its index by rename, which fails across image layers.
ENV PATH=/root/.xlings/subos/current/bin:$PATH
RUN curl -fsSL https://d2learn.org/xlings-install.sh | bash && \
    xlings install "mcpp@${MCPP_VERSION}" -y && mcpp --version

# OpenUSD's Python bindings, for tools/check.sh to validate the scenes WorldForge writes. Pinned: the
# image is named by this file, so a new version means a new image. Only what validation runs is kept:
# the wheel's libraries ship unstripped (206 MB, 132 MB stripped), and pip and bytecode are not needed.
ENV PATH=/opt/usd/bin:$PATH
RUN apt-get update && apt-get install -y --no-install-recommends binutils && \
    python3 -m venv /opt/usd && /opt/usd/bin/pip install --no-cache-dir --no-compile usd-core==26.11 && \
    /opt/usd/bin/pip uninstall -y pip && \
    find /opt/usd -name '*.so*' -type f -exec strip --strip-unneeded {} + && \
    apt-get purge -y --auto-remove binutils && rm -rf /var/lib/apt/lists/*

# Build everything once where CI will build it: mcpp installs the index packages under the project
# (.mcpp/) and addresses them by absolute path. Then keep the dependencies and drop the sources.
# CI uses the image's copy of third_party/index, which regenerate.sh replaces off x86-64.
WORKDIR /opt/wf
COPY . .
RUN [ "$(uname -m)" = x86_64 ] || tools/ci/regenerate.sh
RUN mcpp test --no-run && tools/package.sh /tmp/dist && rm -rf /tmp/dist && \
    find . -mindepth 1 -maxdepth 1 ! -name .mcpp ! -name target ! -name third_party -exec rm -rf {} +
