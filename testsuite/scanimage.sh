#!/bin/sh -u
# testsuite/scanimage.sh -- scanimage test
# Copyright (C) 2026 Sane Developers.
#
# License: GPL-3.0+
#
# Runs the scanimage -T tests against the test backend.

installed=
case ${1:-} in
    --installed) installed=1;;
esac

SRCFILE="${srcdir:-$(dirname "$0")}/testfile.pnm"
OUTFILE="$PWD/outfile.pnm"

CONFDIR=

if test -n "$installed"; then
    if command -v scanimage > /dev/null 2>&1; then
        SCANIMAGE=scanimage
    else
        SCANIMAGE=../frontend/scanimage
        if test ! -x "$SCANIMAGE"; then
            echo "scanimage test: scanimage not built, skipping"
            exit 77
        fi
    fi
else
    SCANIMAGE=../frontend/scanimage

    if test ! -x "$SCANIMAGE"; then
        echo "scanimage test: scanimage not built, skipping"
        exit 77
    fi

    if test ! -f ../backend/libsane-test.la; then
        echo "scanimage test: test backend not built, skipping"
        exit 77
    fi

    CONFDIR="$(mktemp -d)"
    export SANE_CONFIG_DIR="$CONFDIR"
    LD_LIBRARY_PATH="$(cd ../backend/.libs && pwd)${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export LD_LIBRARY_PATH

    printf 'test\n' > "$SANE_CONFIG_DIR/dll.conf"
    printf 'resolution 50.0\n' > "$SANE_CONFIG_DIR/test.conf"
fi

cleanup() {
    rm -f "$OUTFILE"
    test -n "$CONFDIR" && rm -rf "$CONFDIR"
}

trap cleanup EXIT
trap 'exit 1' INT TERM

echo "---> Trying flatbed scanner"
"$SCANIMAGE" -d test -T || exit 1
echo "<--- Flatbed scanner succeeded"

echo "---> Trying three pass flatbed scanner"
"$SCANIMAGE" -d test --mode Color --three-pass=yes -T || exit 1
echo "<--- Three pass scanner succeeded"

echo "---> Trying hand scanner"
"$SCANIMAGE" -d test --hand-scanner=yes -T || exit 1
echo "<--- Hand scanner succeeded"

echo "---> Checking 16 bit color mode"
"$SCANIMAGE" -d test --mode Color --depth 16 --test-picture "Color pattern" \
    --resolution 50 -y 20 -x 20 > "$OUTFILE" || exit 1
cmp -s "$SRCFILE" "$OUTFILE" || exit 1
echo "<--- 16 bit color mode succeeded"

echo "---> Checking three-pass must buffer png"
"$SCANIMAGE" -d test --mode Color --three-pass=yes --test-picture "Color pattern" \
    --format png > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "PNG image data" || exit 1
file "$OUTFILE" | grep -q "157 x 196" || exit 1
echo "<--- three-pass must buffer png"

echo "---> Checking three-pass must buffer jpeg"
"$SCANIMAGE" -d test --mode Color --three-pass=yes --test-picture "Color pattern" \
    --format jpeg > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "JPEG image data" || exit 1
file "$OUTFILE" | grep -q "157x196" || exit 1
echo "<--- three-pass must buffer jpeg"

echo "---> Checking three-pass must buffer pdf"
"$SCANIMAGE" -d test --mode Color --three-pass=yes --test-picture "Color pattern" \
    --format pdf > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "PDF document" || exit 1
echo "<--- three-pass must buffer pdf"

echo "---> Checking unknown height must buffer png"
"$SCANIMAGE" -d test --hand-scanner=yes --mode Color --test-picture "Color pattern" \
    --format png > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "PNG image data" || exit 1
file "$OUTFILE" | grep -q "216 x 334" || exit 1
echo "<--- unknown height must buffer png"

echo "---> Checking unknown height must buffer jpeg"
"$SCANIMAGE" -d test --hand-scanner=yes --mode Color --test-picture "Color pattern" \
    --format jpeg > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "JPEG image data" || exit 1
file "$OUTFILE" | grep -q "216x334" || exit 1
echo "<--- unknown height must buffer jpeg"

echo "---> Checking unknown height must buffer pdf color"
"$SCANIMAGE" -d test --hand-scanner=yes --mode Color --test-picture "Color pattern" \
    --format pdf > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "PDF document" || exit 1
grep -q "DeviceRGB" "$OUTFILE" || exit 1
echo "<--- unknown height must buffer pdf color"

echo "---> Checking unknown height must buffer pdf gray"
"$SCANIMAGE" -d test --hand-scanner=yes --mode Gray --test-picture "Color pattern" \
    --format pdf > "$OUTFILE" || exit 1
file "$OUTFILE" | grep -q "PDF document" || exit 1
grep -q "DeviceGray" "$OUTFILE" || exit 1
echo "<--- unknown height must buffer pdf gray"

echo "**** All tests passed"
