#!/bin/sh
# Runs a script in FreeCAD without a window, for example: cad/run_cad.sh jaladhi.py
#
# FREECAD holds the command when it is not simply "freecad" (another version, an AppImage).
set -e
cd "$(dirname "$0")"
export JALADHI_CAD="$PWD" FREECAD_QT_QPA_PLATFORM=offscreen
# shellcheck disable=SC2086  # the command may have arguments of its own
exec ${FREECAD:-freecad} "$@"
