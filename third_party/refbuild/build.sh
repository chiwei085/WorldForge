#!/usr/bin/env bash
# Usage: third_party/refbuild/build.sh [pkg...]; defaults to all packages in dependency order.
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
export WF_REFBUILD=${WF_REFBUILD:-$HOME/.cache/worldforge/refbuild}
export WF_PREFIX=$WF_REFBUILD/prefix
SRC=$WF_REFBUILD/src BLD=$WF_REFBUILD/build LOG=$WF_REFBUILD/logs
mkdir -p "$SRC" "$BLD" "$LOG" "$WF_PREFIX"
export PKG_CONFIG_LIBDIR=$WF_PREFIX/lib/pkgconfig:$WF_PREFIX/share/pkgconfig PKG_CONFIG_PATH=

declare -A URL=(
  [zlib]=https://github.com/madler/zlib/releases/download/v1.3.2/zlib-1.3.2.tar.gz
  [lz4]=https://github.com/lz4/lz4/archive/refs/tags/v1.10.0.tar.gz
  [eigen]=https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
  [boost]=https://github.com/boostorg/boost/releases/download/boost-1.92.0/boost-1.92.0-cmake.tar.xz
  [flann]=https://github.com/flann-lib/flann/archive/refs/tags/1.9.2.tar.gz
  [opencv]=https://github.com/opencv/opencv/archive/refs/tags/5.0.0.tar.gz
  [pcl]=https://github.com/PointCloudLibrary/pcl/archive/refs/tags/pcl-1.15.1.tar.gz
  [rtabmap]=https://github.com/introlab/rtabmap/archive/refs/tags/0.24.2.tar.gz
  [onetbb]=https://github.com/uxlfoundation/oneTBB/archive/refs/tags/v2023.3.0.tar.gz
  [openusd]=https://github.com/PixarAnimationStudios/OpenUSD/archive/refs/tags/v26.11.1.tar.gz
)
ORDER=(zlib lz4 eigen boost flann opencv pcl rtabmap onetbb openusd)

# Boost libs = top-level boost/<x> includes of the PCL modules we build + rtabmap corelib/utilite.
BOOST_LIBS="iostreams;filesystem;serialization;system;graph;algorithm;random;fusion;property_tree;asio;signals2;dynamic_bitset;math;interprocess;format;circular_buffer;bimap;sort;ptr_container;tokenizer;foreach;lexical_cast;crc;pool;optional;mpl;preprocessor;smart_ptr;numeric_conversion;utility;range;array;concept_check;core;predef;assert;config"
# RTABMAP_OpenCV_COMPONENTS_5 (0.24.2) + features/stereo it includes directly.
OPENCV_MODULES="core,imgproc,imgcodecs,highgui,videoio,video,photo,stitching,calib,features,geometry,flann,stereo"

fetch() {
  [[ -d $SRC/$1 ]] && return
  local t=$SRC/$1.tar
  curl -fsSL "${URL[$1]}" -o "$t"
  sha256sum "$t" | sed "s#  .*#  $1#" >> "$SRC/SHA256SUMS"
  mkdir "$SRC/$1" && tar -xf "$t" -C "$SRC/$1" --strip-components=1 && rm "$t"
  local p; for p in "$HERE"/patches/"$1"/*.patch; do
    [[ ! -e $p ]] || patch -d "$SRC/$1" -p1 < "$p"
  done
}

cm() {
  local p=$1 s=$SRC/$1/$2; shift 2
  cmake -S "$s" -B "$BLD/$p" -G Ninja \
    -DCMAKE_TOOLCHAIN_FILE="$HERE/toolchain.cmake" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$WF_PREFIX" -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DBUILD_SHARED_LIBS=OFF -DBUILD_TESTING=OFF "$@"
  cmake --build "$BLD/$p"
  cmake --install "$BLD/$p"
}

build() {
  case $1 in
  zlib)  cm zlib . -DZLIB_BUILD_SHARED=OFF -DZLIB_BUILD_TESTING=OFF ;;
  lz4)   cm lz4 build/cmake -DLZ4_BUILD_CLI=OFF -DBUILD_STATIC_LIBS=ON ;;
  eigen) cm eigen . -DEIGEN_BUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_PKGCONFIG=ON ;;
  boost) cm boost . "-DBOOST_INCLUDE_LIBRARIES=${BOOST_LIBS}" \
           -DBOOST_IOSTREAMS_ENABLE_ZLIB=OFF -DBOOST_IOSTREAMS_ENABLE_BZIP2=OFF \
           -DBOOST_IOSTREAMS_ENABLE_LZMA=OFF -DBOOST_IOSTREAMS_ENABLE_ZSTD=OFF ;;
  flann) cm flann . -DBUILD_C_BINDINGS=OFF -DBUILD_PYTHON_BINDINGS=OFF -DBUILD_MATLAB_BINDINGS=OFF \
           -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_DOC=OFF -DUSE_OPENMP=OFF -DBUILD_CUDA_LIB=OFF ;;
  opencv) cm opencv . "-DBUILD_LIST=${OPENCV_MODULES}" \
           -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
           -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_DOCS=OFF -DOPENCV_GENERATE_PKGCONFIG=OFF \
           -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF \
           -DWITH_V4L=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_1394=OFF -DWITH_VA=OFF -DWITH_VA_INTEL=OFF \
           -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENEXR=OFF -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF \
           -DWITH_AVIF=OFF -DWITH_JPEGXL=OFF -DWITH_PROTOBUF=OFF -DWITH_FLATBUFFERS=OFF -DWITH_ADE=OFF \
           -DWITH_LAPACK=OFF -DWITH_EIGEN=ON -DWITH_OPENMP=OFF -DWITH_UNIFONT=OFF \
           -DBUILD_ZLIB=OFF -DBUILD_PNG=ON -DBUILD_JPEG=ON -DENABLE_LIBJPEG_TURBO_SIMD=OFF ;;
  pcl)   cm pcl . -DPCL_SHARED_LIBS=OFF -DPCL_ONLY_CORE_POINT_TYPES=ON -DPCL_FLANN_REQUIRED_TYPE=STATIC \
           -DBoost_USE_STATIC_LIBS=ON -DWITH_OPENMP=OFF -DWITH_CUDA=OFF -DWITH_VTK=OFF -DWITH_QHULL=OFF \
           -DWITH_OPENNI=OFF -DWITH_OPENNI2=OFF -DWITH_ENSENSO=OFF -DWITH_DAVIDSDK=OFF -DWITH_DSSDK=OFF \
           -DWITH_RSSDK=OFF -DWITH_RSSDK2=OFF -DWITH_PCAP=OFF -DWITH_PNG=OFF -DWITH_LIBUSB=OFF \
           -DWITH_OPENGL=OFF -DWITH_QT=NO \
           -DBUILD_tools=OFF -DBUILD_apps=OFF -DBUILD_examples=OFF -DBUILD_global_tests=OFF \
           -DBUILD_visualization=OFF -DBUILD_tracking=OFF -DBUILD_recognition=OFF -DBUILD_keypoints=OFF \
           -DBUILD_stereo=OFF -DBUILD_people=OFF -DBUILD_outofcore=OFF -DBUILD_simulation=OFF ;;
  rtabmap) cm rtabmap . -DCMAKE_CXX_STANDARD=17 -DBUILD_APP=OFF -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DWITH_QT=OFF -DWITH_OPENMP=OFF ;;
  onetbb) cm onetbb . -DTBB_TEST=OFF -DTBB_STRICT=OFF -DTBBMALLOC_BUILD=OFF ;;
  # Monolithic, so that no library looks for its plugin as a shared object. Its own plugin variable, because
  # an Isaac Sim shell points PXR_PLUGINPATH_NAME at another OpenUSD.
  openusd) cm openusd . -DPXR_BUILD_MONOLITHIC=ON -DPXR_OVERRIDE_PLUGINPATH_NAME=WF_USD_PLUGINPATH -DPXR_ENABLE_PYTHON_SUPPORT=OFF -DPXR_ENABLE_GL_SUPPORT=OFF \
           -DPXR_BUILD_IMAGING=OFF -DPXR_BUILD_USD_IMAGING=OFF -DPXR_BUILD_USDVIEW=OFF -DPXR_BUILD_EXEC=OFF \
           -DPXR_BUILD_USD_TOOLS=OFF -DPXR_BUILD_USD_VALIDATION=OFF \
           -DPXR_BUILD_TESTS=OFF -DPXR_BUILD_EXAMPLES=OFF -DPXR_BUILD_TUTORIALS=OFF ;;
  *) echo "unknown package $1" >&2; return 1 ;;
  esac
}

pkgs=("$@"); [[ ${#pkgs[@]} -gt 0 ]] || pkgs=("${ORDER[@]}")
for p in "${pkgs[@]}"; do fetch "$p"; done
[[ ${FETCH_ONLY:-0} == 1 ]] && exit 0
for p in "${pkgs[@]}"; do
  echo "=== $p  (log: $LOG/$p.log)"
  build "$p" > "$LOG/$p.log" 2>&1 || { echo "FAILED: $p"; tail -30 "$LOG/$p.log"; exit 1; }
done
echo "=== done; prefix: $WF_PREFIX"
