#!/bin/sh -u
# testsuite/tools/descriptions.sh -- description files parser test
# Copyright (C) 2026 Sane Developers.
#
# License: GPL-3.0+
#
# Runs sane-desc over the real description files and fails on any
# format warning or error, ignoring the patterns listed below.

IGNORED=$(cat <<'EOF'
devices without :
EOF
)

SANEDESC="${SANEDESC:-$(dirname "$0")/../../tools/sane-desc}"

if test $# -eq 0; then
    set -- "$(dirname "$0")/../../doc/descriptions" \
	    "$(dirname "$0")/../../doc/descriptions-external"
fi

if test ! -x "$SANEDESC"; then
    echo "descriptions test: sane-desc not built, skipping"
    exit 77
fi

dirs=
for dir in "$@"; do
    test -d "$dir" || continue
    dirs="$dirs${dirs:+:}$dir"
done

if test -z "$dirs"; then
    echo "descriptions test: no description files found, skipping"
    exit 77
fi

tmp=$(mktemp 2>/dev/null) || {
    echo "descriptions test: cannot create a temporary file"
    exit 77
}
trap 'rm -f "$tmp"' EXIT

"$SANEDESC" -m udev -d 1 -s "$dirs" 2>"$tmp" >/dev/null
status=$?
bad=$(printf '%s\n' "$IGNORED" | grep -v -F -f - "$tmp")

if test "$status" -ne 0; then
    echo "FAIL: sane-desc reports format problems (exit $status):"
    cat "$tmp"
    exit 1
fi

if test -n "$bad"; then
    echo "FAIL: sane-desc reports format problems:"
    echo "$bad"
    exit 1
fi

echo "All description files parse without format warnings"
exit 0
