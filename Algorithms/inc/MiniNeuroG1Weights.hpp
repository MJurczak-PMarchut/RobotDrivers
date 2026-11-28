/*
 * MiniNeuroG1Weights.hpp
 *
 * Built-in default weights of the miniNeuroG1 Z2-equivariant CT-RNN (layout in
 * MiniNeuroG1Net.hpp, 273 floats). Initialized to safe zero defaults (commands 0, 0)
 * until replaced by a trained policy from SumoSimulation/tools/.
 */

#ifndef ALGORITHMS_INC_MININEUROG1WEIGHTS_HPP_
#define ALGORITHMS_INC_MININEUROG1WEIGHTS_HPP_

#include "MiniNeuroG1Net.hpp"

extern const float kNeuroG1DefaultWeights[kNeuroG1Weights] = {0.0f};

#endif /* ALGORITHMS_INC_MININEUROG1WEIGHTS_HPP_ */
