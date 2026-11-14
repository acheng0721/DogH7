#!/usr/bin/env bash
# Install the Ubuntu/Debian tools in the user's directory, without sudo.
set -euo pipefail
export LC_ALL=C

for tool in apt-get dpkg-deb dpkg-architecture; do
    command -v "$tool" >/dev/null || { echo "This installer requires Ubuntu/Debian ($tool missing)." >&2; exit 1; }
done
command -v cmake >/dev/null || { echo "Install CMake >= 3.22 first: sudo apt-get install cmake" >&2; exit 1; }

prefix="$HOME/.local/share/dogh7-tools"
cache="$HOME/.cache/dogh7-tools/debs"
packages=(gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev ninja-build openocd gdb-multiarch)
mkdir -p "$prefix/bin" "$cache"

# Let APT resolve required dependencies using the host's installed packages.
# A simulation avoids root access and does not change the system packages.
resolution="$(apt-get --simulate --no-install-recommends install "${packages[@]}")"
mapfile -t dependencies < <(printf '%s\n' "$resolution" | awk '$1 == "Inst" {print $2}')
packages+=("${dependencies[@]}")
mapfile -t packages < <(printf '%s\n' "${packages[@]}" | sort -u)
archives="$(apt-get --print-uris download "${packages[@]}")"
(
    cd -- "$cache"
    apt-get download "${packages[@]}"
)
while read -r archive; do
    dpkg-deb -x "$cache/$archive" "$prefix"
done < <(printf '%s\n' "$archives" | awk '{print $2}')

# Recreate the newlib links normally installed by package post-install hooks.
ln -sfn newlib "$prefix/usr/lib/arm-none-eabi/lib"
ln -sfn ../../include/newlib "$prefix/usr/lib/arm-none-eabi/include"

# Keep private shared libraries and OpenOCD scripts with their binaries.
multiarch="$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
cat > "$prefix/bin/.run-tool" <<EOF
#!/usr/bin/env bash
set -euo pipefail
prefix="\$(cd -- "\$(dirname -- "\${BASH_SOURCE[0]}")/.." && pwd)"
export LD_LIBRARY_PATH="\$prefix/usr/lib/$multiarch:\$prefix/lib/$multiarch\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}"
tool="\$(basename -- "\$0")"
if [[ "\$tool" == openocd ]]; then
    export OPENOCD_SCRIPTS="\$prefix/usr/share/openocd/scripts"
fi
exec "\$prefix/usr/bin/\$tool" "\$@"
EOF
chmod +x "$prefix/bin/.run-tool"
for binary in "$prefix"/usr/bin/arm-none-eabi-* "$prefix"/usr/bin/{ninja,openocd,gdb-multiarch}; do
    ln -sfn .run-tool "$prefix/bin/$(basename -- "$binary")"
done

"$prefix/bin/arm-none-eabi-gcc" --version | sed -n '1p'
"$prefix/bin/ninja" --version
"$prefix/bin/openocd" --version
echo "Tools installed in $prefix"
echo 'Build: ./scripts/build.sh'
echo 'Flash: ./scripts/flash.sh'
