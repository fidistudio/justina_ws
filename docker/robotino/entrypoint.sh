#!/bin/bash
# Run a command with the workspace of the image sourced.
set -e
source /opt/justina/install/setup.bash
exec "$@"
