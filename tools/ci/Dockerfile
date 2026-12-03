# The CI build environment: mcpp, its toolchains and the compiled third-party stack (OpenCV, PCL,
# RTAB-Map, Boost), so that a CI run compiles WorldForge only. Rebuilt when this file, tools/refbuild, mcpp.lock
# or third_party/index change (see .github/workflows/ci.yml); build context: the repository root.
FROM ubuntu:24.04
ARG MCPP_VERSION=2026.11.27.1
ENV DEBIAN_FRONTEND=noninteractive XLINGS_NON_INTERACTIVE=1 HOME=/root
RUN apt-get update && \
    apt-get install -y --no-install-recommends ca-certificates clang-format cmake curl file git libgcc-13-dev \
        ninja-build patch python3 unzip xz-utils && \
    rm -rf /var/lib/apt/lists/*

# libgcc-13-dev: mcpp's libgcc_s.so is a linker script that asks for the host's libgcc.a.
# As mcpp's README installs it: xlings, then mcpp through xlings.
# One layer: xlings replaces its index by rename, which fails across image layers.
ENV PATH=/root/.xlings/subos/current/bin:$PATH
RUN curl -fsSL https://d2learn.org/xlings-install.sh | bash && \
    xlings install "mcpp@${MCPP_VERSION}" -y && mcpp --version

# Build everything once where CI will build it: mcpp installs the index packages under the project
# (.mcpp/) and addresses them by absolute path. Then keep the dependencies and drop the sources.
# third_party/index describes the stack's x86-64 build; elsewhere it is regenerated here from a
# CMake reference build with mcpp's toolchain, and CI uses the image's copy.
WORKDIR /opt/wf
COPY . .
RUN if [ "$(uname -m)" != x86_64 ]; then \
        mcpp fetch && tools/refbuild/build.sh && tools/refbuild/gen_mcpp.py && rm -rf /root/.cache/worldforge; \
    fi
RUN mcpp test --no-run && tools/package.sh /tmp/dist && rm -rf /tmp/dist && \
    find . -mindepth 1 -maxdepth 1 ! -name .mcpp ! -name target ! -name third_party -exec rm -rf {} +
