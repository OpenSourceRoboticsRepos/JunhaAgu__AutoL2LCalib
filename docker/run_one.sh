#!/bin/bash
# run_one.sh <dir_to_dataset/> <dataset_name> <data_type> <out_dir>
set -e
cd /opt/AutoL2LCalib/MATLAB_VERSION
mkdir -p "$4"
octave-cli --no-gui --no-window-system /opt/docker/run_calib.m "$@" 2>&1 | tee "$4/octave.log"
exit ${PIPESTATUS[0]}
