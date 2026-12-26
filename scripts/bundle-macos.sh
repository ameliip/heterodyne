#!/usr/bin/env bash
# Builds the Heterodyne GUI and CLI and assembles (and ad-hoc signs) dist/Heterodyne.app.
# The GUI is Contents/MacOS/Heterodyne; the CLI is bundled alongside it as
# Contents/MacOS/heterodyne-cli (a distinct name, because the default macOS filesystem is
# case-insensitive) so the signed app bundle is the only macOS artifact.
#
# Usage: scripts/bundle-macos.sh [--target <triple>] [--profile <name>] [--output <dir>] [--no-build]
# Defaults: target aarch64-apple-darwin, profile release, output dist.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET="${MACOS_TARGET:-aarch64-apple-darwin}"
PROFILE="${PROFILE:-release}"
OUTPUT="${OUTPUT_DIR:-dist}"
BUILD=1

while [ "$#" -gt 0 ]; do
    case "$1" in
        --target)
            TARGET="$2"
            shift 2
            ;;
        --profile)
            PROFILE="$2"
            shift 2
            ;;
        --output)
            OUTPUT="$2"
            shift 2
            ;;
        --no-build)
            BUILD=0
            shift
            ;;
        *)
            echo "unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

case "$TARGET" in
    aarch64-apple-darwin|"") ;;
    *)
        echo "warning: bundling target $TARGET; only arm64 is officially supported" >&2
        ;;
esac

VERSION="$(awk '
    /^\[workspace\.package\]/ { section = 1; next }
    /^\[/ { section = 0 }
    section && $1 == "version" { gsub(/"/, "", $3); print $3; exit }
' Cargo.toml)"
if [ -z "$VERSION" ]; then
    echo "could not read [workspace.package] version from Cargo.toml" >&2
    exit 1
fi

if [ "$BUILD" -eq 1 ]; then
    BUILD_ARGS=(build --locked --profile "$PROFILE" -p heterodyne-app -p heterodyne-cli)
    if [ -n "$TARGET" ]; then
        BUILD_ARGS+=(--target "$TARGET")
    fi
    cargo "${BUILD_ARGS[@]}"
fi

# Cargo places the built-in dev profile in target/debug.
BUILD_DIR="$PROFILE"
if [ "$PROFILE" = "dev" ]; then
    BUILD_DIR="debug"
fi

if [ -n "$TARGET" ]; then
    BIN_DIR="target/$TARGET/$BUILD_DIR"
else
    BIN_DIR="target/$BUILD_DIR"
fi
APP_BIN="$BIN_DIR/heterodyne-app"
CLI_BIN="$BIN_DIR/heterodyne"
if [ ! -f "$APP_BIN" ]; then
    echo "binary not found: $APP_BIN" >&2
    exit 1
fi
if [ ! -f "$CLI_BIN" ]; then
    echo "CLI binary not found: $CLI_BIN" >&2
    exit 1
fi

APP="$OUTPUT/Heterodyne.app"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"

cp "$APP_BIN" "$APP/Contents/MacOS/Heterodyne"
cp "$CLI_BIN" "$APP/Contents/MacOS/heterodyne-cli"
chmod +x "$APP/Contents/MacOS/Heterodyne" "$APP/Contents/MacOS/heterodyne-cli"
cmp -s "$APP_BIN" "$APP/Contents/MacOS/Heterodyne" || {
    echo "GUI executable was overwritten in the bundle" >&2
    exit 1
}
cmp -s "$CLI_BIN" "$APP/Contents/MacOS/heterodyne-cli" || {
    echo "CLI executable missing from the bundle" >&2
    exit 1
}
cp crates/app/assets/AppIcon.icns "$APP/Contents/Resources/AppIcon.icns"
sed "s/@VERSION@/$VERSION/g" packaging/macos/Info.plist > "$APP/Contents/Info.plist"
printf 'APPL????' > "$APP/Contents/PkgInfo"

plutil -lint "$APP/Contents/Info.plist" >/dev/null
codesign --force --deep --sign - "$APP"
codesign --verify --deep --strict "$APP"

echo "built $APP (version $VERSION, target ${TARGET:-host})"
