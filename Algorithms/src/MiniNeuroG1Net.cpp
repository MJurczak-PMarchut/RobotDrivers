/*
 * MiniNeuroG1Net.cpp
 *
 * Exact Z2 left-right mirror-equivariant CT-RNN forward pass for miniNeuroG1
 * (layout in MiniNeuroG1Net.hpp): 27+4r -> 16[8p] -> 2, 273 weights, 360 MACs,
 * 18 tanhf calls (< 5 us on STM32H743 @ 480 MHz).
 */
#if defined(ROBOT_MINI_NEURO_G1) || defined(ROBOT_ALGO_SELECT)
#include "MiniNeuroG1Net.hpp"
#include <math.h>

#include "MiniNeuroG1Weights.hpp"

float NeuroG1Weights[kNeuroG1Weights];

namespace neuro_g1 {
static NeuroG1RecState s_rec_state{};
} // namespace neuro_g1

namespace {

struct InputIndexTables {
	std::size_t pair_l[kNeuroG1BasePairs] = {};
	std::size_t pair_r[kNeuroG1BasePairs] = {};
	std::size_t even[kNeuroG1EvenInputs] = {};
	std::size_t odd[kNeuroG1OddInputs] = {};
};

constexpr InputIndexTables BuildInputIndexTables(void)
{
	InputIndexTables t{};
	std::size_t p = 0;
	std::size_t e = 0;
	std::size_t o = 0;
	for (std::size_t i = 0; i < kNeuroG1BaseInputs; ++i)
	{
		switch (kNeuroG1Inputs[i].parity)
		{
		case NEUROG1_PARITY_PAIR_L:
			t.pair_l[p] = i;
			t.pair_r[p] = i + 1;
			++p;
			++i;
			break;
		case NEUROG1_PARITY_EVEN:
			t.even[e++] = i;
			break;
		case NEUROG1_PARITY_ODD:
			t.odd[o++] = i;
			break;
		case NEUROG1_PARITY_PAIR_R:
			break;
		}
	}
	return t;
}

constexpr InputIndexTables kIdx = BuildInputIndexTables();

static inline float Clamp1(float x)
{
	return (x > 1.0f) ? 1.0f : (x < -1.0f) ? -1.0f : x;
}

} // namespace

void NeuroG1ForwardStep(const float weights[kNeuroG1Weights],
                        const float in[kNeuroG1BaseInputs],
                        NeuroG1RecState &rec,
                        float dt_ms,
                        bool use_recurrent,
                        float out[kNeuroG1Outputs])
{
	// Gather paired inputs (base pairs + recurrent feedback pairs).
	float x_l[kNeuroG1TotalPairs];
	float x_r[kNeuroG1TotalPairs];
	for (std::size_t p = 0; p < kNeuroG1BasePairs; ++p)
	{
		x_l[p] = in[kIdx.pair_l[p]];
		x_r[p] = in[kIdx.pair_r[p]];
	}
	for (std::size_t r = 0; r < kNeuroG1RecurrentPairs; ++r)
	{
		x_l[kNeuroG1BasePairs + r] = use_recurrent ? rec.l[r] : 0.0f;
		x_r[kNeuroG1BasePairs + r] = use_recurrent ? rec.r[r] : 0.0f;
	}

	float x_even[kNeuroG1EvenInputs];
	for (std::size_t i = 0; i < kNeuroG1EvenInputs; ++i)
	{
		x_even[i] = in[kIdx.even[i]];
	}

	float x_odd[kNeuroG1OddInputs];
	for (std::size_t i = 0; i < kNeuroG1OddInputs; ++i)
	{
		x_odd[i] = in[kIdx.odd[i]];
	}

	float h_l[kNeuroG1HiddenPairs];
	float h_r[kNeuroG1HiddenPairs];

	constexpr std::size_t kOffSame = 0;
	constexpr std::size_t kOffCross = kNeuroG1TotalPairs;
	constexpr std::size_t kOffEven = 2 * kNeuroG1TotalPairs;
	constexpr std::size_t kOffOdd = kOffEven + kNeuroG1EvenInputs;
	constexpr std::size_t kOffBias = kOffOdd + kNeuroG1OddInputs;

	for (std::size_t k = 0; k < kNeuroG1HiddenPairs; ++k)
	{
		const float *w = &weights[kNeuroG1HiddenOffset + k * kNeuroG1PairWeights];
		const float *w_same = w + kOffSame;
		const float *w_cross = w + kOffCross;
		const float *w_even = w + kOffEven;
		const float *w_odd = w + kOffOdd;

		// Symmetric (even) and antisymmetric (odd) projections computed once per pair.
		float s_k = w[kOffBias];
		for (std::size_t i = 0; i < kNeuroG1EvenInputs; ++i)
		{
			s_k += w_even[i] * x_even[i];
		}
		float a_k = 0.0f;
		for (std::size_t i = 0; i < kNeuroG1OddInputs; ++i)
		{
			a_k += w_odd[i] * x_odd[i];
		}

		float z_l = s_k + a_k;
		float z_r = s_k - a_k;
		for (std::size_t p = 0; p < kNeuroG1TotalPairs; ++p)
		{
			z_l += w_same[p] * x_l[p] + w_cross[p] * x_r[p];
			z_r += w_same[p] * x_r[p] + w_cross[p] * x_l[p];
		}

		h_l[k] = tanhf(z_l);
		h_r[k] = tanhf(z_r);
	}

	// Continuous-time leaky recurrence on the first kNeuroG1RecurrentPairs hidden pairs.
	if (use_recurrent)
	{
		const float dt = (dt_ms > 0.0f) ? dt_ms : 0.0f;
		for (std::size_t r = 0; r < kNeuroG1RecurrentPairs; ++r)
		{
			const float alpha = dt / (kNeuroG1RecTauMs[r] + dt);
			const float keep = 1.0f - alpha;
			rec.l[r] = keep * rec.l[r] + alpha * h_l[r];
			rec.r[r] = keep * rec.r[r] + alpha * h_r[r];
		}
	}

	// Equivariant (throttle, steer) head with scaled clamped tanh.
	const float *w_out = &weights[kNeuroG1OutputOffset];
	const float *v_t = w_out;
	const float b_t = w_out[kNeuroG1HiddenPairs];
	const float *v_s = w_out + kNeuroG1HiddenPairs + 1;

	float z_t = b_t;
	float z_s = 0.0f;
	for (std::size_t k = 0; k < kNeuroG1HiddenPairs; ++k)
	{
		z_t += v_t[k] * (h_l[k] + h_r[k]);
		z_s += v_s[k] * (h_l[k] - h_r[k]);
	}

	const float throttle = Clamp1(kNeuroG1OutputScale * tanhf(z_t));
	const float steer = Clamp1(kNeuroG1OutputScale * tanhf(z_s));
	out[0] = Clamp1(throttle - steer);
	out[1] = Clamp1(throttle + steer);
}

void NeuroG1Forward(const float in[kNeuroG1BaseInputs],
                    float dt_ms,
                    bool use_recurrent,
                    float out[kNeuroG1Outputs])
{
	NeuroG1ForwardStep(NeuroG1Weights, in, neuro_g1::s_rec_state, dt_ms, use_recurrent, out);
}

void NeuroG1ResetRecState(void)
{
	neuro_g1::s_rec_state = NeuroG1RecState{};
}

NeuroG1RecState NeuroG1GetRecState(void)
{
	return neuro_g1::s_rec_state;
}

void NeuroG1MirrorInput(const float in[kNeuroG1BaseInputs], float out[kNeuroG1BaseInputs])
{
	for (std::size_t i = 0; i < kNeuroG1BaseInputs; ++i)
	{
		switch (kNeuroG1Inputs[i].parity)
		{
		case NEUROG1_PARITY_PAIR_L:
			out[i] = in[i + 1];
			out[i + 1] = in[i];
			++i;
			break;
		case NEUROG1_PARITY_EVEN:
			out[i] = in[i];
			break;
		case NEUROG1_PARITY_ODD:
			out[i] = -in[i];
			break;
		case NEUROG1_PARITY_PAIR_R:
			break;
		}
	}
}

const char *NeuroG1ParityName(NeuroG1Parity parity)
{
	switch (parity)
	{
	case NEUROG1_PARITY_EVEN:   return "even";
	case NEUROG1_PARITY_ODD:    return "odd";
	case NEUROG1_PARITY_PAIR_L: return "pair_l";
	case NEUROG1_PARITY_PAIR_R: return "pair_r";
	}
	return "unknown";
}
#endif
