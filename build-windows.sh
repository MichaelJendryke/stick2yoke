#!/usr/bin/env bash
# Builds dist/stick2yoke.exe on Linux.
#
# Needs: nix, and the Rust target (once): rustup target add x86_64-pc-windows-gnu
# The Windows compiler comes from nix. Its threading library is a separate nix
# package that has to be put on the link path by hand.
set -euo pipefail

cd "$(dirname "$0")"

TARGET=x86_64-pc-windows-gnu
PTHREADS=$(nix build --no-link --print-out-paths 'nixpkgs#pkgsCross.mingwW64.windows.pthreads' | head -n 1)

export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=x86_64-w64-mingw32-gcc
export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_RUSTFLAGS="-L native=${PTHREADS}/lib"

nix shell 'nixpkgs#pkgsCross.mingwW64.stdenv.cc' -c cargo build --release --target "${TARGET}"

mkdir -p dist
cp "target/${TARGET}/release/stick2yoke.exe" dist/stick2yoke.exe
echo "built dist/stick2yoke.exe"
