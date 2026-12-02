# Reference-build toolchain: reproduces mcpp's llvm@23.1.6 + gcc.libstdcxx@16.1.0.1
# row (flags copied from `mcpp build -v` / build.ninja) so CMake-built third-party
# code shares one ABI with mcpp-built code. Hermetic: no host headers or libraries.
# Re-read by every try_compile, so inputs come from the environment.

set(_X   "$ENV{HOME}/.mcpp/registry/data/xpkgs")
set(LLVM  "${_X}/xim-x-llvm/23.1.6")
set(GLIBC "${_X}/xim-x-glibc/2.44.3")
set(KHDR  "${_X}/xim-x-linux-headers/5.11.1")
set(GCCRT "${_X}/xim-x-gcc-runtime/15.1.0")
set(STDCXX "$ENV{HOME}/.mcpp/xpkgs/gcc-x-libstdcxx/16.1.0.1")

set(CMAKE_C_COMPILER   "${LLVM}/bin/clang")
set(CMAKE_CXX_COMPILER "${LLVM}/bin/clang++")
set(CMAKE_AR           "${LLVM}/bin/llvm-ar")
set(CMAKE_RANLIB       "${LLVM}/bin/llvm-ranlib")

set(_sys "--no-default-config -nostdlibinc -isystem ${KHDR}/include -isystem ${GLIBC}/include")
set(CMAKE_C_FLAGS_INIT   "${_sys}")
set(CMAKE_CXX_FLAGS_INIT "-nostdinc++ -isystem ${STDCXX}/cxx -isystem ${STDCXX}/cxx/x86_64-linux-gnu -isystem ${STDCXX}/cxx/backward ${_sys}")

set(_ld "--no-default-config -stdlib=libstdc++ -fuse-ld=lld --rtlib=compiler-rt --unwindlib=libgcc \
-L${LLVM}/lib/x86_64-unknown-linux-gnu -Wl,-rpath,${LLVM}/lib/x86_64-unknown-linux-gnu \
-L${GCCRT}/lib64 -Wl,-rpath,${GCCRT}/lib64 \
-L${STDCXX}/lib -Wl,-rpath,${STDCXX}/lib \
-B${GLIBC}/lib64 -L${GLIBC}/lib64 -Wl,-rpath,${GLIBC}/lib64 \
-Wl,--dynamic-linker=${GLIBC}/lib64/ld-linux-x86-64.so.2 \
-Wl,--push-state,--as-needed -latomic -Wl,--pop-state")
set(CMAKE_EXE_LINKER_FLAGS_INIT    "${_ld}")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "${_ld}")
set(CMAKE_MODULE_LINKER_FLAGS_INIT "${_ld}")

# Only our prefix and the managed glibc are searched for libraries/headers/packages.
set(CMAKE_FIND_ROOT_PATH "$ENV{WF_PREFIX};${GLIBC}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
