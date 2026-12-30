# Match mcpp's toolchain ABI; environment inputs survive CMake try_compile.

# The version mcpp resolved on x86-64, else the one this machine's mcpp installed.
function(payload var dir version)
  if(NOT EXISTS "${dir}/${version}")
    file(GLOB found "${dir}/*")
    list(GET found -1 found)
    get_filename_component(version "${found}" NAME)
  endif()
  set(${var} "${dir}/${version}" PARENT_SCOPE)
endfunction()

set(_X   "$ENV{HOME}/.mcpp/registry/data/xpkgs")
payload(LLVM  "${_X}/xim-x-llvm" 23.1.6)
payload(GLIBC "${_X}/xim-x-glibc" 2.44.3)
payload(KHDR  "${_X}/xim-x-linux-headers" 5.11.1)
payload(GCCRT "${_X}/xim-x-gcc-runtime" 15.1.0)
payload(STDCXX "$ENV{HOME}/.mcpp/xpkgs/gcc-x-libstdcxx" 16.1.0.1)
set(ARCH "${CMAKE_HOST_SYSTEM_PROCESSOR}")
file(GLOB LOADER "${GLIBC}/lib64/ld-linux-*.so.*")

set(CMAKE_C_COMPILER   "${LLVM}/bin/clang")
set(CMAKE_CXX_COMPILER "${LLVM}/bin/clang++")
set(CMAKE_AR           "${LLVM}/bin/llvm-ar")
set(CMAKE_RANLIB       "${LLVM}/bin/llvm-ranlib")

set(_sys "--no-default-config -nostdlibinc -isystem ${KHDR}/include -isystem ${GLIBC}/include")
set(CMAKE_C_FLAGS_INIT   "${_sys}")
set(CMAKE_CXX_FLAGS_INIT "-nostdinc++ -isystem ${STDCXX}/cxx -isystem ${STDCXX}/cxx/${ARCH}-linux-gnu -isystem ${STDCXX}/cxx/backward ${_sys}")

set(_ld "--no-default-config -stdlib=libstdc++ -fuse-ld=lld --rtlib=compiler-rt --unwindlib=libgcc \
-L${LLVM}/lib/${ARCH}-unknown-linux-gnu -Wl,-rpath,${LLVM}/lib/${ARCH}-unknown-linux-gnu \
-L${GCCRT}/lib64 -Wl,-rpath,${GCCRT}/lib64 \
-L${STDCXX}/lib -Wl,-rpath,${STDCXX}/lib \
-B${GLIBC}/lib64 -L${GLIBC}/lib64 -Wl,-rpath,${GLIBC}/lib64 \
-Wl,--dynamic-linker=${LOADER} \
-Wl,--push-state,--as-needed -latomic -Wl,--pop-state")
set(CMAKE_EXE_LINKER_FLAGS_INIT    "${_ld}")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "${_ld}")
set(CMAKE_MODULE_LINKER_FLAGS_INIT "${_ld}")

set(CMAKE_FIND_ROOT_PATH "$ENV{WF_PREFIX};${GLIBC}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
