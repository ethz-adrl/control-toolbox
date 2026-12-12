#!/bin/bash

sudo apt-get update
yes Y | sudo apt-get install liblapack-dev
yes Y | sudo apt-get install libeigen3-dev
sudo ./install_cmake.sh
yes Y | sudo apt-get install coinor-libipopt-dev
yes Y | sudo apt-get install libboost-all-dev
yes Y | sudo apt install libomp-dev
yes Y | sudo apt install clang
yes Y | sudo apt install python3 python3-dev python3-numpy python3-matplotlib
sudo ./install_cppadcg.sh
