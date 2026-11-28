#!/usr/bin/env bash
# Link an executable beside its destination, then publish it with one rename.
# Running callers keep the previous executable until the new link succeeds.
set -Eeuo pipefail

if (( $# < 3 )) || [[ $2 != -- ]]; then
    echo "usage: $0 OUTPUT -- LINK_COMMAND [ARG ...]" >&2
    exit 2
fi
link_output=$1
shift 2
link_dir=$(dirname -- "$link_output")
link_name=$(basename -- "$link_output")
link_tmp=$(mktemp "$link_dir/.$link_name.link.XXXXXX")
trap 'rm -f -- "$link_tmp"' EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

"$@" -o "$link_tmp"
mv -f -- "$link_tmp" "$link_output"
