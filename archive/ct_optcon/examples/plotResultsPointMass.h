/**********************************************************************************************************************
This file is part of the Control Toolbox
(https://github.com/ethz-adrl/control-toolbox), copyright by ETH Zurich.
Licensed under the BSD-2 license (see LICENSE file in main directory)
**********************************************************************************************************************/

#pragma once

#include <iostream>

template <size_t STATE_DIM, size_t CONTROL_DIM>
void plotResultsPointMass(
    const ct::core::StateVectorArray<STATE_DIM>& stateArray,
    const ct::core::ControlVectorArray<CONTROL_DIM>& controlArray,
    const ct::core::TimeArray& timeArray, const double /*r*/,
    const double /*x_obst*/, const double /*y_obst*/) {
  if (stateArray.size() == 0 || timeArray.size() == 0) {
    return;
  }
  std::cout << "Trajectory summary: steps=" << stateArray.size()
            << " controls=" << controlArray.size() << " t=["
            << timeArray.front() << ", " << timeArray.back() << "]"
            << " x_final=[" << stateArray.back().transpose() << "]"
            << std::endl;
}
