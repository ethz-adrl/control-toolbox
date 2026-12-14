/**********************************************************************************************************************
This file is part of the Control Toolbox
(https://github.com/ethz-adrl/control-toolbox), copyright by ETH Zurich.
Licensed under the BSD-2 license (see LICENSE file in main directory)
**********************************************************************************************************************/

#pragma once

#include <iostream>

inline void plotResults(const ct::core::StateVectorArray<2>& stateArray,
                        const ct::core::ControlVectorArray<1>& controlArray,
                        const ct::core::TimeArray& timeArray) {
  if (stateArray.size() == 0 || timeArray.size() == 0) {
    return;
  }
  std::cout << "Trajectory summary: steps=" << stateArray.size()
            << " controls=" << controlArray.size() << " t=["
            << timeArray.front() << ", " << timeArray.back() << "]"
            << " x_final=[" << stateArray.back().transpose() << "]"
            << std::endl;
}
