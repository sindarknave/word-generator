#!/bin/sh
set -eu
cd "$(dirname "$0")"
# Regenerate outlined lettering for both the panel and the keycaps.
for editable in res/*Text.svg; do
    inkscape "$editable" --export-text-to-path --export-plain-svg \
        --export-filename="${editable%Text.svg}.svg"
done
