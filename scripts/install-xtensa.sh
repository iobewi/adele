#!/usr/bin/env bash
# Install the qualified Linux x86_64 toolchain into a fresh directory.
# Optional second argument: directory containing the three verified tarballs,
# e.g. for an offline installation. Names below must match.
set -euo pipefail
dest="${1:?Usage: install-xtensa.sh NEW_DIRECTORY [ARCHIVE_DIRECTORY]}"
archive_dir="${2:-}"
test "$(uname -s)-$(uname -m)" = Linux-x86_64
mkdir "$dest"
dest="$(cd "$dest" && pwd)"
mkdir "$dest/downloads"
fetch() {
    local name="$1" url="$2" digest="$3"
    if [[ -n "$archive_dir" ]]; then
        cp "$archive_dir/$name" "$dest/downloads/$name"
    else
        curl --fail --location --retry 3 "$url" -o "$dest/downloads/$name"
    fi
    printf '%s  %s\n' "$digest" "$dest/downloads/$name" | sha256sum --check
}
fetch rust.tar.xz 'https://github.com/esp-rs/rust-build/releases/download/v1.97.0.0/rust-1.97.0.0-x86_64-unknown-linux-gnu.tar.xz' a99bfee69221e9ff6d86388f6811ee688cd405e6a0400a3cd1784e8d463e9d99
fetch src.tar.xz 'https://github.com/esp-rs/rust-build/releases/download/v1.97.0.0/rust-src-1.97.0.0.tar.xz' 568d688b9f8f332ec4d04657544fad23e99ce11e9e6cf5835979e68a28c68b73
fetch gcc.tar.xz 'https://github.com/espressif/crosstool-NG/releases/download/esp-16.1.0_20260609/xtensa-esp-elf-16.1.0_20260609-x86_64-linux-gnu.tar.xz' f708752ebb35cab21f184b2574114ed1187619db0edb8a4ba913c06ca2fa675e
tar -xf "$dest/downloads/rust.tar.xz" -C "$dest"
tar -xf "$dest/downloads/src.tar.xz" -C "$dest"
tar -xf "$dest/downloads/gcc.tar.xz" -C "$dest"
"$dest/rust-nightly-x86_64-unknown-linux-gnu/install.sh" --prefix="$dest/installed" --components=rustc,cargo,clippy-preview,rust-std-x86_64-unknown-linux-gnu --disable-ldconfig
"$dest/rust-src-nightly/install.sh" --prefix="$dest/installed" --disable-ldconfig
rustup toolchain link esp "$dest/installed"
export PATH="$dest/xtensa-esp-elf/bin:$PATH"
# Keep the release archives/extracted install sources out of build caches.
if [[ -n "${GITHUB_PATH:-}" ]]; then
    printf '%s\n' "$dest/xtensa-esp-elf/bin" >> "$GITHUB_PATH"
fi
printf 'Add to PATH: %s\n' "$dest/xtensa-esp-elf/bin"
rustc +esp -Vv
cargo +esp -V
xtensa-esp32s3-elf-gcc --version
xtensa-esp32s3-elf-ld --version
