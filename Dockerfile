# solo-collisions (Solo12 leg self-collision: capsule distances generated as C code
# with Pinocchio + CppADCodeGen, checked against hpp-fcl).
#
# The code dates from June 2020 and uses the Pinocchio 2.4 / hpp-fcl 1.4 API
# (boost::shared_ptr geometries, Frame::parent), so the stack is built from source
# at 2020 versions on Ubuntu 20.04 (CPU only, no GPU needed).
#
# Build:   docker build --progress=plain -t osrr/thibnoel__solo-collisions:demo .
#          (MAKE_JOBS build arg, default 3, sets the parallel compile jobs)
# Run:     docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/thibnoel__solo-collisions:demo
#          -> runs docker/run_demo.sh: the upstream sep_cg_demo and end2end_cg_demo,
#             then docker/solo_autocollision_check (24 leg-leg capsule pairs, generated
#             code vs FCL on N_CONFIGS random configurations), ending with
#             "[demo] RESULT: PASS|FAIL".
#          docker run --rm -e N_CONFIGS=1000 osrr/thibnoel__solo-collisions:demo
#          docker run --rm -it osrr/thibnoel__solo-collisions:demo bash

FROM ubuntu:20.04

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    PREFIX=/opt/openrobots
ENV CMAKE_PREFIX_PATH=${PREFIX} \
    LD_LIBRARY_PATH=${PREFIX}/lib \
    PKG_CONFIG_PATH=${PREFIX}/lib/pkgconfig

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates pkg-config \
        libeigen3-dev libboost-all-dev liburdfdom-dev liboctomap-dev libassimp-dev \
    && rm -rf /var/lib/apt/lists/* \
    && git config --global url."https://github.com/".insteadOf git://github.com/

WORKDIR /deps
# CppAD + CppADCodeGen (code generation backend)
RUN git clone --depth 1 -b 20200000.3 https://github.com/coin-or/CppAD.git \
    && cmake -S CppAD -B CppAD/build -DCMAKE_INSTALL_PREFIX=${PREFIX} -Dcppad_prefix=${PREFIX} \
    && make -C CppAD/build -j${MAKE_JOBS} install \
    && git clone --depth 1 -b v2.4.3 https://github.com/joaoleal/CppADCodeGen.git \
    && sed -i 's/^ADD_SUBDIRECTORY(test EXCLUDE_FROM_ALL)/# tests need googletest sources: skipped/' CppADCodeGen/CMakeLists.txt \
    && cmake -S CppADCodeGen -B CppADCodeGen/build -DCMAKE_INSTALL_PREFIX=${PREFIX} \
         -DCPPAD_HOME=${PREFIX}/include \
    && make -C CppADCodeGen/build -j${MAKE_JOBS} install \
    && rm -rf /deps/*
# hpp-fcl 1.4 (collision checking, boost::shared_ptr API)
RUN git clone --depth 1 --recursive -b v1.4.5 https://github.com/humanoid-path-planner/hpp-fcl.git \
    && cmake -S hpp-fcl -B hpp-fcl/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=${PREFIX} \
         -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_TESTING=OFF -DINSTALL_DOCUMENTATION=OFF \
    && make -C hpp-fcl/build -j${MAKE_JOBS} install \
    && rm -rf /deps/*
# Pinocchio 2.4 with collision + code-generation support, no Python
RUN git clone --depth 1 --recursive -b v2.4.5 https://github.com/stack-of-tasks/pinocchio.git \
    && cmake -S pinocchio -B pinocchio/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=${PREFIX} \
         -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_TESTING=OFF -DBUILD_UTILS=OFF -DINSTALL_DOCUMENTATION=OFF \
         -DBUILD_WITH_COLLISION_SUPPORT=ON -DBUILD_WITH_CODEGEN_SUPPORT=ON -DBUILD_WITH_URDF_SUPPORT=ON \
    && make -C pinocchio/build -j${MAKE_JOBS} install \
    && rm -rf /deps/*
# Solo12 URDF + meshes at the path hard-coded in the sources
RUN git clone --depth 1 -b v3.4.0 https://github.com/Gepetto/example-robot-data.git \
    && mkdir -p ${PREFIX}/share/example-robot-data \
    && cp -r example-robot-data/robots ${PREFIX}/share/example-robot-data/ \
    && test -f ${PREFIX}/share/example-robot-data/robots/solo_description/robots/solo12.urdf \
    && rm -rf /deps/*

COPY . /opt/solo-collisions
WORKDIR /opt/solo-collisions
# The jrl-cmakemodules submodule (cmake/) is not populated in a plain clone:
# fetch the pinned commit from the GitHub mirror if it is empty.
RUN if [ ! -f cmake/base.cmake ]; then \
        rm -rf cmake && git clone https://github.com/jrl-umi3218/jrl-cmakemodules.git cmake \
        && git -C cmake checkout 44bb9d8eaa23ed40607204fe269358673e34f2ee; \
    fi \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && make -C build -j${MAKE_JOBS} \
    && g++ -std=c++11 -O2 -I src -I ${PREFIX}/include -I /usr/include/eigen3 \
         -DPINOCCHIO_WITH_HPP_FCL -DPINOCCHIO_WITH_URDFDOM -DPINOCCHIO_WITH_CPPADCG_SUPPORT -DPINOCCHIO_WITH_CPPAD_SUPPORT \
         docker/solo_autocollision_check.cpp -o build/solo_autocollision_check \
         -L ${PREFIX}/lib -lpinocchio -lhpp-fcl -lurdfdom_model -lboost_filesystem -lboost_serialization -ldl

# solo12.urdf refers to its meshes as package://example-robot-data/robots/...;
# Pinocchio resolves package:// URIs through ROS_PACKAGE_PATH as well.
ENV ROS_PACKAGE_PATH=${PREFIX}/share

RUN useradd -m -s /bin/bash solo
USER solo
WORKDIR /home/solo
CMD ["/opt/solo-collisions/docker/run_demo.sh"]
