#!/bin/bash
set -x

rm -rf /opt/blasfeo /opt/hpipm

echo "Now installing blasfeo, using a specific commit/tag (!)"
cd /tmp || exit 1
rm -rf blasfeo/
git clone https://github.com/giaf/blasfeo.git
cd /tmp/blasfeo || exit 1
git checkout 0.1.2
mkdir -p build && cd build || exit 1
cmake ..
make
sudo make install

echo "Now installing hpipm, using a specific commit/tag (!)"
cd /tmp || exit 1
rm -rf hpipm/
git clone https://github.com/giaf/hpipm.git
cd /tmp/hpipm || exit 1
git checkout 0.1.3
mkdir -p build && cd build || exit 1
cmake ..
make
sudo make install
