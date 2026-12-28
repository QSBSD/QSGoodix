#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
VERSION="${VERSION:-1.0.0}"
SYSDIR="${SYSDIR:-/usr/src/sys}"
ROOT="$(pwd)"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
STAGE="$WORK/stage"
REL="$(freebsd-version -k | cut -d- -f1)"

make clean SYSDIR="$SYSDIR"
make SYSDIR="$SYSDIR"

mkdir -p "$STAGE/boot/modules" "$STAGE/usr/local/share/doc/qsgoodix" "$ROOT/dist"
install -m 555 "$(make SYSDIR="$SYSDIR" -V .OBJDIR)/QSGoodix.ko" "$STAGE/boot/modules/QSGoodix.ko"
install -m 444 LICENSE "$STAGE/usr/local/share/doc/qsgoodix/LICENSE"

cat > "$WORK/+MANIFEST" <<MAN
name: qsgoodix
version: "$VERSION"
origin: sysutils/qsgoodix
comment: "Goodix touchscreen driver (I2C, ACPI)"
desc: "FreeBSD kernel module for Goodix I2C touchscreens, built for FreeBSD $REL"
maintainer: "quardinimus@gmail.com"
www: "https://github.com/QSBSD/QSGoodix"
prefix: /usr/local
licenselogic: single
licenses: [BSD2CLAUSE]
scripts: {
  post-install: "/usr/sbin/kldxref /boot/modules",
  post-deinstall: "/usr/sbin/kldxref /boot/modules"
}
messages: [
  {message: "sysrc kld_list+=\"ig4 QSGoodix\"", type: install}
]
MAN

cat > "$WORK/plist" <<PL
/boot/modules/QSGoodix.ko
share/doc/qsgoodix/LICENSE
PL

pkg create -M "$WORK/+MANIFEST" -p "$WORK/plist" -r "$STAGE" -o "$WORK"
cp "$WORK/qsgoodix-$VERSION.pkg" "$ROOT/dist/qsgoodix-$VERSION-freebsd$REL-$(uname -p).pkg"
cp "$STAGE/boot/modules/QSGoodix.ko" "$ROOT/dist/QSGoodix-freebsd$REL-$(uname -p).ko"
make cleandir SYSDIR="$SYSDIR"
