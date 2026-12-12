#!/bin/bash

yes Y | sudo apt-get install llvm

mkdir -p /tmp/cppadcg_deps
cd /tmp/cppadcg_deps || exit 1
wget https://github.com/coin-or/CppAD/archive/20200000.3.tar.gz
tar -xzf 20200000.3.tar.gz
cd CppAD-20200000.3 || exit 1
mkdir -p build && cd build || exit 1
cmake -Dcppad_prefix:PATH="/usr/local" ..
sudo make install

git clone https://github.com/joaoleal/CppADCodeGen.git /tmp/CppADCodeGen
cd /tmp/CppADCodeGen || exit 1
git checkout v2.4.3
mkdir -p build && cd build || exit 1
cmake ..
make
sudo make install
