#!/bin/sh
# Builds the Gazebo Harmonic sim image used by runSimHarmonicMulti.sh.
# Slow (PX4 compile, ~20-40 min) and only needed once per PX4_TAG.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
docker build --tag px4-harmonic-sim --file "$HERE/PX4HarmonicSim.dockerfile" \
	--build-arg PX4_TAG="${PX4_TAG:-v1.17.0}" "$HERE"
