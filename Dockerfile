# Builds for the host what the harness loads and runs: libcdblock.so with GCC 14 for Linux and
# cdblock.dll with llvm-mingw for Windows x64 into build/ of the repository mounted at /src, and
# GNU binutils' as, ld and objcopy for sh-elf, which assemble card code, into build/binutils/linux/
# and windows/. The two platforms' binutils sit apart, as Windows runs an extensionless file before
# the .exe beside it. The libraries link the C++ runtime statically, so everything needs only the C
# library. Each library builds in its own copy of the sources, so neither's objects reach build/,
# where a native make keeps its own.
#
# The Windows build compiles and links the tests in tests/emulator/ too, against llvm-mingw's
# libc++, so code that builds with GCC's libstdc++ alone fails here. They do not run, and stay out
# of build/.
#
#   docker build -t cdblock-build .
#   docker run --rm -v "$PWD:/src" --user "$(id -u):$(id -g)" cdblock-build   # Linux
#   docker run --rm -v "${PWD}:/src" cdblock-build                            # Windows, PowerShell
#   docker run --rm -v "${PWD}:/src" cdblock-build build-cdblock windows      # one platform alone

FROM gcc:14@sha256:1ea81e094f614fd2ed066316651dbac8eecb4d36add2ddd8a26151374c85c52c

ARG LLVM_MINGW=llvm-mingw-20261020-ucrt-ubuntu-22.04-x86_64
ARG LLVM_MINGW_SHA256=55064b60b991a1e1e8090b8c2f84e82b22cfe5903d12c159d65064cf5e8ae335
RUN curl -fsSL -o /tmp/llvm-mingw.tar.xz \
        https://github.com/mstorsjo/llvm-mingw/releases/download/20261020/$LLVM_MINGW.tar.xz \
    && echo "$LLVM_MINGW_SHA256  /tmp/llvm-mingw.tar.xz" | sha256sum -c - \
    && mkdir /opt/llvm-mingw \
    && tar -xJf /tmp/llvm-mingw.tar.xz -C /opt/llvm-mingw --strip-components=1 \
    && rm /tmp/llvm-mingw.tar.xz
ENV PATH=/opt/llvm-mingw/bin:$PATH

# The tarball's GNU signature was checked when it was pinned.
ARG BINUTILS=binutils-2.47
ARG BINUTILS_SHA256=154ab23b60070e8f27013c22977f1129425d67d1e8acd6e13010e617811e4cff
RUN <<"EOF"
set -e
curl -fsSL -o /tmp/binutils.tar.xz https://ftp.gnu.org/gnu/binutils/$BINUTILS.tar.xz
echo "$BINUTILS_SHA256  /tmp/binutils.tar.xz" | sha256sum -c -
tar -xJf /tmp/binutils.tar.xz -C /tmp
for platform in linux windows; do
    mkdir -p /tmp/build-$platform /opt/binutils/$platform
    cd /tmp/build-$platform
    if [ $platform = windows ]; then host="--host=x86_64-w64-mingw32"; exe=.exe; else host=; exe=; fi
    /tmp/$BINUTILS/configure --target=sh-elf $host --prefix=/tmp/install-$platform --disable-nls \
        --disable-werror --disable-plugins --disable-gprofng --without-zstd --without-debuginfod \
        --without-msgpack LDFLAGS=-s
    # Installed, not taken from the build tree, where a Windows host's programs are libtool wrappers.
    make -j"$(nproc)" all-gas all-ld all-binutils
    make install-gas install-ld install-binutils
    for tool in as ld objcopy; do
        cp /tmp/install-$platform/bin/sh-elf-$tool$exe /opt/binutils/$platform/
    done
done
rm -rf /tmp/*
EOF

COPY --chmod=755 <<"EOF" /usr/local/bin/build-cdblock
#!/bin/sh
# build-cdblock [linux] [windows], both when none is named.
set -e
mkdir -p build/binutils
for platform in ${*:-linux windows}; do
    rm -rf /tmp/$platform
    mkdir /tmp/$platform
    cp -r Makefile include src /tmp/$platform
    case $platform in
    linux)
        make -C /tmp/linux -j"$(nproc)" build/libcdblock.so LDFLAGS="-static-libstdc++ -static-libgcc"
        cp /tmp/linux/build/libcdblock.so build/ ;;
    windows)
        # The tests link the library's release objects, built once for both.
        mkdir /tmp/windows/tests
        cp -r tests/emulator /tmp/windows/tests
        make -C /tmp/windows -j"$(nproc)" build/cdblock.dll build/tests.exe OS=Windows_NT \
            CXX=x86_64-w64-mingw32-clang++ SANITIZE=0
        cp /tmp/windows/build/cdblock.dll build/ ;;
    *)
        echo "build-cdblock: no platform $platform, only linux and windows" >&2
        exit 1 ;;
    esac
    cp -r /opt/binutils/$platform build/binutils/
done
EOF

WORKDIR /src
CMD ["build-cdblock"]
