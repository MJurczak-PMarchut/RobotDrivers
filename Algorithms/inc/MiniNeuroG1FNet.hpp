/*
 * MiniNeuroG1FNet.hpp
 *
 * Single-source-of-truth descriptor and Z2 left-right mirror-equivariant CT-RNN
 * for miniNeuroG1F:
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
 * Weight layout in NeuroG1FWeights[NEUROG1F_WEIGHTS]:
 *   Hidden pair k in [0, K), base offset = k * kNeuroG1FPairWeights (stride 32):
 *     [0 .. n_P' - 1]                         w_same  (6: 4 base pairs + 2 rec pairs)
 *     [n_P' .. 2*n_P' - 1]                    w_cross (6: 4 base pairs + 2 rec pairs)
 *     [2*n_P' .. 2*n_P' + n_S - 1]            w_even  (10: even inputs in X-macro order)
 *     [2*n_P' + n_S .. 2*n_P' + n_S + n_A -1] w_odd   (9: odd inputs in X-macro order)
 *     [2*n_P' + n_S + n_A]                    bias    (1)
 *   Output block, base offset = kNeuroG1FOutputOffset (256):
 *     [0 .. K - 1]                            v_T     (8: multiplies h_L[k] + h_R[k])
 *     [K]                                     b_T     (1: throttle bias)
 *     [K + 1 .. 2*K]                          v_S     (8: multiplies h_L[k] - h_R[k]; zero bias)
 *
 * Output mapping:
 *   T = clamp(1.15 * tanh(b_T + sum_k v_T[k] * (h_L[k] + h_R[k])), -1, 1)
 *   S = clamp(1.15 * tanh(      sum_k v_S[k] * (h_L[k] - h_R[k])), -1, 1)
 *   u_L = clamp(T - S, -1, 1),  u_R = clamp(T + S, -1, 1)
 */

#ifndef ALGORITHMS_INC_MININEUROG1FNET_HPP_
#define ALGORITHMS_INC_MININEUROG1FNET_HPP_

#include <cstddef>
#include <cstdint>

enum NeuroG1FParity : uint8_t {
	NEUROG1F_PARITY_EVEN = 0,
	NEUROG1F_PARITY_ODD = 1,
	NEUROG1F_PARITY_PAIR_L = 2,
	NEUROG1F_PARITY_PAIR_R = 3
};

// Single-source-of-truth base input table: (ENUM, "name", PARITY, PAIR_ID).
// Paired inputs MUST appear as adjacent (PAIR_L, PAIR_R) entries with sequential pair_id 0..n_P-1.
#define NEUROG1F_INPUT_LIST(X) \
	X(NN_G1F_IN_FL_PROX,        "fl_prox",        NEUROG1F_PARITY_PAIR_L,  0) \
	X(NN_G1F_IN_FR_PROX,        "fr_prox",        NEUROG1F_PARITY_PAIR_R,  0) \
	X(NN_G1F_IN_FL_VEL,         "fl_vel",         NEUROG1F_PARITY_PAIR_L,  1) \
	X(NN_G1F_IN_FR_VEL,         "fr_vel",         NEUROG1F_PARITY_PAIR_R,  1) \
	X(NN_G1F_IN_FL_SIG,         "fl_sig",         NEUROG1F_PARITY_PAIR_L,  2) \
	X(NN_G1F_IN_FR_SIG,         "fr_sig",         NEUROG1F_PARITY_PAIR_R,  2) \
	X(NN_G1F_IN_PREV_LEFT,      "prev_l",         NEUROG1F_PARITY_PAIR_L,  3) \
	X(NN_G1F_IN_PREV_RIGHT,     "prev_r",         NEUROG1F_PARITY_PAIR_R,  3) \
	X(NN_G1F_IN_RR_PROX,        "rr_prox",        NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_RR_VEL,         "rr_vel",         NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_RR_SIG,         "rr_sig",         NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_SINCE_DET,      "since_det",      NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_SINCE_DET_LONG, "since_det_long", NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_SINCE_LINE,     "since_line",     NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_SINCE_START,    "since_start",    NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_ACCEL_FWD,      "accel_fwd",      NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_SINCE_COLL,     "since_coll",     NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_COLL_BLIND,     "coll_blind",     NEUROG1F_PARITY_EVEN,   -1) \
	X(NN_G1F_IN_DET_SIDE,       "det_side",       NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_TURNED,         "turned",         NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_LINE_SIDE,      "line_side",      NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_LINE_TURNED,    "line_turned",    NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_ATTACK_ERR,     "attack_err",     NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_START_DIR,      "start_dir",      NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_GYRO_Z,         "gyro_z",         NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_ACCEL_LAT,      "accel_lat",      NEUROG1F_PARITY_ODD,    -1) \
	X(NN_G1F_IN_COLL_SIDE,      "coll_side",      NEUROG1F_PARITY_ODD,    -1)

enum NeuroG1FInput : int {
#define NEUROG1F_ENUM_ENTRY(id, name, parity, pair_id) id,
	NEUROG1F_INPUT_LIST(NEUROG1F_ENUM_ENTRY)
#undef NEUROG1F_ENUM_ENTRY
	NN_G1F_IN_COUNT
};

struct NeuroG1FInputDesc {
	const char *name;
	NeuroG1FParity parity;
	int8_t pair_id;
};

inline constexpr NeuroG1FInputDesc kNeuroG1FInputs[] = {
#define NEUROG1F_DESC_ENTRY(id, name, parity, pair_id) {name, parity, pair_id},
	NEUROG1F_INPUT_LIST(NEUROG1F_DESC_ENTRY)
#undef NEUROG1F_DESC_ENTRY
};

inline constexpr std::size_t kNeuroG1FBaseInputs = sizeof(kNeuroG1FInputs) / sizeof(kNeuroG1FInputs[0]);
static_assert(kNeuroG1FBaseInputs == static_cast<std::size_t>(NN_G1F_IN_COUNT), "input enum/table mismatch");

constexpr std::size_t NeuroG1FCountParity(NeuroG1FParity p)
{
	std::size_t count = 0;
	for (std::size_t i = 0; i < kNeuroG1FBaseInputs; ++i)
	{
		if (kNeuroG1FInputs[i].parity == p)
		{
			++count;
		}
	}
	return count;
}

constexpr bool NeuroG1FValidateInputLayout(void)
{
	int8_t next_pair = 0;
	for (std::size_t i = 0; i < kNeuroG1FBaseInputs; ++i)
	{
		const NeuroG1FInputDesc &d = kNeuroG1FInputs[i];
		if (d.parity == NEUROG1F_PARITY_PAIR_L)
		{
			if (i + 1 >= kNeuroG1FBaseInputs) return false;
			const NeuroG1FInputDesc &r = kNeuroG1FInputs[i + 1];
			if (r.parity != NEUROG1F_PARITY_PAIR_R) return false;
			if (d.pair_id != next_pair || r.pair_id != next_pair) return false;
			++next_pair;
			++i;
		}
		else if (d.parity == NEUROG1F_PARITY_PAIR_R)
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
static_assert(NeuroG1FValidateInputLayout(), "NEUROG1F_INPUT_LIST pair adjacency / pair_id invariant violated");

inline constexpr std::size_t kNeuroG1FBasePairs = NeuroG1FCountParity(NEUROG1F_PARITY_PAIR_L);
inline constexpr std::size_t kNeuroG1FEvenInputs = NeuroG1FCountParity(NEUROG1F_PARITY_EVEN);
inline constexpr std::size_t kNeuroG1FOddInputs = NeuroG1FCountParity(NEUROG1F_PARITY_ODD);
inline constexpr std::size_t kNeuroG1FHiddenPairs = 8;
inline constexpr std::size_t kNeuroG1FHidden = 2 * kNeuroG1FHiddenPairs;
inline constexpr std::size_t kNeuroG1FRecurrentPairs = 2;
inline constexpr std::size_t kNeuroG1FTotalPairs = kNeuroG1FBasePairs + kNeuroG1FRecurrentPairs;
inline constexpr std::size_t kNeuroG1FTotalInputs = kNeuroG1FBaseInputs + 2 * kNeuroG1FRecurrentPairs;
inline constexpr std::size_t kNeuroG1FOutputs = 2;

inline constexpr std::size_t kNeuroG1FPairWeights =
	1 + kNeuroG1FEvenInputs + kNeuroG1FOddInputs + 2 * kNeuroG1FTotalPairs;
inline constexpr std::size_t kNeuroG1FHiddenOffset = 0;
inline constexpr std::size_t kNeuroG1FOutputOffset = kNeuroG1FHiddenPairs * kNeuroG1FPairWeights;
inline constexpr std::size_t kNeuroG1FWeights = kNeuroG1FOutputOffset + 1 + 2 * kNeuroG1FHiddenPairs;

static_assert(kNeuroG1FBaseInputs == 27, "expected 27 base inputs");
static_assert(kNeuroG1FBasePairs == 4 && kNeuroG1FEvenInputs == 10 && kNeuroG1FOddInputs == 9, "expected 4p/10e/9o");
static_assert(kNeuroG1FRecurrentPairs <= kNeuroG1FHiddenPairs, "recurrent pairs must not exceed hidden pairs");
static_assert(kNeuroG1FWeights == 273, "expected 273 weights for 27+4r -> 16[8p] -> 2");

#define NEUROG1F_INPUTS  static_cast<int>(kNeuroG1FBaseInputs)
#define NEUROG1F_HIDDEN  static_cast<int>(kNeuroG1FHidden)
#define NEUROG1F_OUTPUTS static_cast<int>(kNeuroG1FOutputs)
#define NEUROG1F_WEIGHTS static_cast<int>(kNeuroG1FWeights)

inline constexpr float kNeuroG1FOutputScale = 1.15f;
inline constexpr float kNeuroG1FRecTauMs[kNeuroG1FRecurrentPairs] = {150.0f, 800.0f};

// Continuous-time leaky recurrent state (2 mirrored pairs).
struct NeuroG1FRecState {
	float l[kNeuroG1FRecurrentPairs] = {0.0f, 0.0f};
	float r[kNeuroG1FRecurrentPairs] = {0.0f, 0.0f};
};

// Current trainable weights (run-time parameters).
extern float NeuroG1FWeights[kNeuroG1FWeights];
// Built-in defaults (MiniNeuroG1FWeights.hpp).
extern const float kNeuroG1FDefaultWeights[kNeuroG1FWeights];

// Pure Z2-equivariant CT-RNN step using explicit weights and recurrent state.
// Updates `rec` in place when `use_recurrent` is true (zeros recurrent feedback when false).
void NeuroG1FForwardStep(const float weights[kNeuroG1FWeights],
                        const float in[kNeuroG1FBaseInputs],
                        NeuroG1FRecState &rec,
                        float dt_ms,
                        bool use_recurrent,
                        float out[kNeuroG1FOutputs]);

// Firmware-facing wrappers operating on NeuroG1FWeights and internal recurrent state.
void NeuroG1FForward(const float in[kNeuroG1FBaseInputs],
                    float dt_ms,
                    bool use_recurrent,
                    float out[kNeuroG1FOutputs]);
void NeuroG1FResetRecState(void);
NeuroG1FRecState NeuroG1FGetRecState(void);

// Applies the exact Z2 left-right mirror permutation M to a base input vector.
void NeuroG1FMirrorInput(const float in[kNeuroG1FBaseInputs], float out[kNeuroG1FBaseInputs]);

// Returns the parity string ("even", "odd", "pair_l", "pair_r") for schema serialization.
const char *NeuroG1FParityName(NeuroG1FParity parity);

#endif /* ALGORITHMS_INC_MININEUROG1FNET_HPP_ */
