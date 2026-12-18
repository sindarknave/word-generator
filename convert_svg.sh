#!/bin/sh
set -eu
cd "$(dirname "$0")"
# Rack's SVG renderer needs outlined type. Keep the editable source intact.
inkscape res/WordGeneratorText.svg --export-text-to-path --export-plain-svg \
    --export-filename=res/WordGenerator.svg
