#!/bin/bash

set -e

BUILD_DIR="build-debug"
mkdir -p $BUILD_DIR
cd $BUILD_DIR

cmake -DCMAKE_BUILD_TYPE=Debug ..

make -j TSDMP generate_data TSDMP_zj
