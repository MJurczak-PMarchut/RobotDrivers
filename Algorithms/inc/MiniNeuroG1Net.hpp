/*
 * MiniNeuroG1Net.hpp
 *
 * Single-source-of-truth descriptor and Z2 left-right mirror-equivariant CT-RNN
 * for miniNeuroG1:
 *
 *   27 base inputs (4 L/R pairs + 10 even + 9 odd)
 *   + 4 CT-RNN recurrent states (2 L/R pairs, tau = 150 ms, 800 ms)
 *   -> 16 tanh hidden units (K = 8 mirrored pairs)
 *   -> scaled equivariant (throttle, steer) -> clamped (left, right) motor powers
 *
 * Total trainable weights: K * (1 + n_S + n_A + 2 * n_P') + (1 + 2 * K)
 *                        = 8 * (1 + 10 + 9 + 12) + 17 = 273 floats.
 * Total MACs per forward pass: 8 * (10 + 9 + 24) + 16 = 360 MACs.
 *
 * Weight layout in NeuroG1Weights[NEUROG1_WEIGHTS]:
 *   Hidden pair k in [0, K), base offset = k * kNeuroG1PairWeights (stride 32):
 *     [0 .. n_P' - 1]                         w_same  (6: 4 base pairs + 2 rec pairs)
 *     [n_P' .. 2*n_P' - 1]                    w_cross (6: 4 base pairs + 2 rec pairs)
 *     [2*n_P' .. 2*n_P' + n_S - 1]            w_even  (10: even inputs in X-macro order)
 *     [2*n_P' + n_S .. 2*n_P' + n_S + n_A -1] w_odd   (9: odd inputs in X-macro order)
 *     [2*n_P' + n_S + n_A]                    bias    (1)
 *   Output block, base offset = kNeuroG1OutputOffset (256):
 *     [0 .. K - 1]                            v_T     (8: multiplies h_L[k] + h_R[k])
 *     [K]                                     b_T     (1: throttle bias)
 *     [K + 1 .. 2*K]                          v_S     (8: multiplies h_L[k] - h_R[k]; zero bias)
 *
 * Output mapping:
 *   T = clamp(1.15 * tanh(b_T + sum_k v_T[k] * (h_L[k] + h_R[k])), -1, 1)
 *   S = clamp(1.15 * tanh(      sum_k v_S[k] * (h_L[k] - h_R[k])), -1, 1)
 *   u_L = clamp(T - S, -1, 1),  u_R = clamp(T + S, -1, 1)
 */

#ifndef ALGORITHMS_INC_MININEUROG1NET_HPP_
#define ALGORITHMS_INC_MININEUROG1NET_HPP_

#include <cstddef>
#include <cstdint>

enum NeuroG1Parity : uint8_t {
	NEUROG1_PARITY_EVEN = 0,
	NEUROG1_PARITY_ODD = 1,
	NEUROG1_PARITY_PAIR_L = 2,
	NEUROG1_PARITY_PAIR_R = 3
};

// Single-source-of-truth base input table: (ENUM, "name", PARITY, PAIR_ID).
// Paired inputs MUST appear as adjacent (PAIR_L, PAIR_R) entries with sequential pair_id 0..n_P-1.
#define NEUROG1_INPUT_LIST(X) \
	X(NN_G1_IN_FL_PROX,        "fl_prox",        NEUROG1_PARITY_PAIR_L,  0) \
	X(NN_G1_IN_FR_PROX,        "fr_prox",        NEUROG1_PARITY_PAIR_R,  0) \
	X(NN_G1_IN_FL_VEL,         "fl_vel",         NEUROG1_PARITY_PAIR_L,  1) \
	X(NN_G1_IN_FR_VEL,         "fr_vel",         NEUROG1_PARITY_PAIR_R,  1) \
	X(NN_G1_IN_FL_SIG,         "fl_sig",         NEUROG1_PARITY_PAIR_L,  2) \
	X(NN_G1_IN_FR_SIG,         "fr_sig",         NEUROG1_PARITY_PAIR_R,  2) \
	X(NN_G1_IN_PREV_LEFT,      "prev_l",         NEUROG1_PARITY_PAIR_L,  3) \
	X(NN_G1_IN_PREV_RIGHT,     "prev_r",         NEUROG1_PARITY_PAIR_R,  3) \
	X(NN_G1_IN_RR_PROX,        "rr_prox",        NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_RR_VEL,         "rr_vel",         NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_RR_SIG,         "rr_sig",         NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_SINCE_DET,      "since_det",      NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_SINCE_DET_LONG, "since_det_long", NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_SINCE_LINE,     "since_line",     NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_SINCE_START,    "since_start",    NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_ACCEL_FWD,      "accel_fwd",      NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_SINCE_COLL,     "since_coll",     NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_COLL_BLIND,     "coll_blind",     NEUROG1_PARITY_EVEN,   -1) \
	X(NN_G1_IN_DET_SIDE,       "det_side",       NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_TURNED,         "turned",         NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_LINE_SIDE,      "line_side",      NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_LINE_TURNED,    "line_turned",    NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_ATTACK_ERR,     "attack_err",     NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_START_DIR,      "start_dir",      NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_GYRO_Z,         "gyro_z",         NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_ACCEL_LAT,      "accel_lat",      NEUROG1_PARITY_ODD,    -1) \
	X(NN_G1_IN_COLL_SIDE,      "coll_side",      NEUROG1_PARITY_ODD,    -1)

enum NeuroG1Input : int {
#define NEUROG1_ENUM_ENTRY(id, name, parity, pair_id) id,
	NEUROG1_INPUT_LIST(NEUROG1_ENUM_ENTRY)
#undef NEUROG1_ENUM_ENTRY
	NN_G1_IN_COUNT
};

struct NeuroG1InputDesc {
	const char *name;
	NeuroG1Parity parity;
	int8_t pair_id;
};

inline constexpr NeuroG1InputDesc kNeuroG1Inputs[] = {
#define NEUROG1_DESC_ENTRY(id, name, parity, pair_id) {name, parity, pair_id},
	NEUROG1_INPUT_LIST(NEUROG1_DESC_ENTRY)
#undef NEUROG1_DESC_ENTRY
};

inline constexpr std::size_t kNeuroG1BaseInputs = sizeof(kNeuroG1Inputs) / sizeof(kNeuroG1Inputs[0]);
static_assert(kNeuroG1BaseInputs == static_cast<std::size_t>(NN_G1_IN_COUNT), "input enum/table mismatch");

constexpr std::size_t NeuroG1CountParity(NeuroG1Parity p)
{
	std::size_t count = 0;
	for (std::size_t i = 0; i < kNeuroG1BaseInputs; ++i)
	{
		if (kNeuroG1Inputs[i].parity == p)
		{
			++count;
		}
	}
	return count;
}

constexpr bool NeuroG1ValidateInputLayout(void)
{
	int8_t next_pair = 0;
	for (std::size_t i = 0; i < kNeuroG1BaseInputs; ++i)
	{
		const NeuroG1InputDesc &d = kNeuroG1Inputs[i];
		if (d.parity == NEUROG1_PARITY_PAIR_L)
		{
			if (i + 1 >= kNeuroG1BaseInputs) return false;
			const NeuroG1InputDesc &r = kNeuroG1Inputs[i + 1];
			if (r.parity != NEUROG1_PARITY_PAIR_R) return false;
			if (d.pair_id != next_pair || r.pair_id != next_pair) return false;
			++next_pair;
			++i;
		}
		else if (d.parity == NEUROG1_PARITY_PAIR_R)
		{
			return false;
		}
		else
		{
			if (d.pair_id != -1) return false;
		}
	}
	return true;
}
static_assert(NeuroG1ValidateInputLayout(), "NEUROG1_INPUT_LIST pair adjacency / pair_id invariant violated");

inline constexpr std::size_t kNeuroG1BasePairs = NeuroG1CountParity(NEUROG1_PARITY_PAIR_L);
inline constexpr std::size_t kNeuroG1EvenInputs = NeuroG1CountParity(NEUROG1_PARITY_EVEN);
inline constexpr std::size_t kNeuroG1OddInputs = NeuroG1CountParity(NEUROG1_PARITY_ODD);
inline constexpr std::size_t kNeuroG1HiddenPairs = 8;
inline constexpr std::size_t kNeuroG1Hidden = 2 * kNeuroG1HiddenPairs;
inline constexpr std::size_t kNeuroG1RecurrentPairs = 2;
inline constexpr std::size_t kNeuroG1TotalPairs = kNeuroG1BasePairs + kNeuroG1RecurrentPairs;
inline constexpr std::size_t kNeuroG1TotalInputs = kNeuroG1BaseInputs + 2 * kNeuroG1RecurrentPairs;
inline constexpr std::size_t kNeuroG1Outputs = 2;

inline constexpr std::size_t kNeuroG1PairWeights =
	1 + kNeuroG1EvenInputs + kNeuroG1OddInputs + 2 * kNeuroG1TotalPairs;
inline constexpr std::size_t kNeuroG1HiddenOffset = 0;
inline constexpr std::size_t kNeuroG1OutputOffset = kNeuroG1HiddenPairs * kNeuroG1PairWeights;
inline constexpr std::size_t kNeuroG1Weights = kNeuroG1OutputOffset + 1 + 2 * kNeuroG1HiddenPairs;

static_assert(kNeuroG1BaseInputs == 27, "expected 27 base inputs");
static_assert(kNeuroG1BasePairs == 4 && kNeuroG1EvenInputs == 10 && kNeuroG1OddInputs == 9, "expected 4p/10e/9o");
static_assert(kNeuroG1RecurrentPairs <= kNeuroG1HiddenPairs, "recurrent pairs must not exceed hidden pairs");
static_assert(kNeuroG1Weights == 273, "expected 273 weights for 27+4r -> 16[8p] -> 2");

#define NEUROG1_INPUTS  static_cast<int>(kNeuroG1BaseInputs)
#define NEUROG1_HIDDEN  static_cast<int>(kNeuroG1Hidden)
#define NEUROG1_OUTPUTS static_cast<int>(kNeuroG1Outputs)
#define NEUROG1_WEIGHTS static_cast<int>(kNeuroG1Weights)

inline constexpr float kNeuroG1OutputScale = 1.15f;
inline constexpr float kNeuroG1RecTauMs[kNeuroG1RecurrentPairs] = {150.0f, 800.0f};

// Continuous-time leaky recurrent state (2 mirrored pairs).
struct NeuroG1RecState {
	float l[kNeuroG1RecurrentPairs] = {0.0f, 0.0f};
	float r[kNeuroG1RecurrentPairs] = {0.0f, 0.0f};
};

// Current trainable weights (run-time parameters).
extern float NeuroG1Weights[kNeuroG1Weights];
// Built-in defaults (MiniNeuroG1Weights.hpp).
extern const float kNeuroG1DefaultWeights[kNeuroG1Weights];

// Pure Z2-equivariant CT-RNN step using explicit weights and recurrent state.
// Updates `rec` in place when `use_recurrent` is true (zeros recurrent feedback when false).
void NeuroG1ForwardStep(const float weights[kNeuroG1Weights],
                        const float in[kNeuroG1BaseInputs],
                        NeuroG1RecState &rec,
                        float dt_ms,
                        bool use_recurrent,
                        float out[kNeuroG1Outputs]);

// Firmware-facing wrappers operating on NeuroG1Weights and internal recurrent state.
void NeuroG1Forward(const float in[kNeuroG1BaseInputs],
                    float dt_ms,
                    bool use_recurrent,
                    float out[kNeuroG1Outputs]);
void NeuroG1ResetRecState(void);
NeuroG1RecState NeuroG1GetRecState(void);

// Applies the exact Z2 left-right mirror permutation M to a base input vector.
void NeuroG1MirrorInput(const float in[kNeuroG1BaseInputs], float out[kNeuroG1BaseInputs]);

// Returns the parity string ("even", "odd", "pair_l", "pair_r") for schema serialization.
const char *NeuroG1ParityName(NeuroG1Parity parity);

#endif /* ALGORITHMS_INC_MININEUROG1NET_HPP_ */
