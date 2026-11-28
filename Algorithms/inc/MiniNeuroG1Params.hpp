/*
 * MiniNeuroG1Params.hpp
 *
 * Run-time parameters of the miniNeuroG1 strategy:
 *  - the 24 V1 FSM parameters (reproducing miniNeuroV1 bit-for-bit in policy_mode 0 when
 *    rear_turn_enable = 0, coll_turn_enable = 0, oob_mode = 0);
 *  - G1 policy/DAgger/OOB/teacher/IMU-mount switches;
 *  - the 273 Z2-equivariant CT-RNN weights nn_w0000 .. nn_w0272 (MiniNeuroG1Net.hpp).
 */

#ifndef ALGORITHMS_INC_MININEUROG1PARAMS_HPP_
#define ALGORITHMS_INC_MININEUROG1PARAMS_HPP_

#include <stddef.h>

#include "MiniNeuroG1Net.hpp"

typedef struct {
	// Opponent detection (V1)
	double detection_distance_mm;
	double forward_band_mm;
	double tof_eval_timeout_ms;
	double tof_stale_ms;
	double sig_threshold_gain;
	double sig_threshold_cap;

	// Motor powers [-1, 1] (V1)
	double attack_speed;
	double turn_outer_speed;
	double turn_inner_speed;
	double search_spin_speed;
	double search2_speed;
	double oob_back_speed;
	double oob_turn_speed;

	// Timings (V1)
	double oob_stop_ms;
	double oob_back_ms;
	double oob_turn_ms;
	double search_strategy_change_ms;
	double search2_back_ms;
	double search2_turn_deg;
	double rotation_timeout_ms;

	// Heading PID (V1)
	double pid_kp;
	double pid_ki;
	double pid_kd;

	// Behaviour switches (V1)
	double oob_turn_mode;             // 0: towards last detection; 1: away from single line sensor

	// miniNeuroG1 policy & network switches
	double policy_mode;               // 0: teacher FSM; 1: NEURAL; 2: shadow-teacher DAgger
	double dagger_beta;               // policy_mode 2 blend: beta * u_teacher + (1 - beta) * u_student
	double net_use_rear;              // 1: rear sensor inputs active; 0: read 0
	double net_use_rec;               // 1: CT-RNN leaky recurrence active; 0: zeroed

	// Adaptive OOB safety envelope
	double oob_mode;                  // 0: legacy hard OOB; 1: opponent-aware & rear check; 2: single-sensor grace watchdog
	double oob_back_min_ms;           // minimum OOB_BACK duration in oob_mode >= 1
	double oob_rear_stop_mm;          // rear obstacle cutoff to shorten OOB_BACK in oob_mode >= 1
	double oob_grace_ms;              // single-sensor grace window in oob_mode == 2

	// Upgraded teacher switches (opt-in; 0 matches V1)
	double rear_turn_enable;          // 1: 180-deg rear ambush spin when !front_det && rear < rear_dist_mm
	double rear_dist_mm;              // rear trigger distance for teacher spin
	double coll_turn_enable;          // 1: blind-collision spin toward lateral impact direction

	// Fine IMU yaw rotation [deg] applied after hardware/host axis mapping and tilt-tare
	double imu_mount_yaw_deg;
} MiniNeuroG1Params_t;

extern MiniNeuroG1Params_t NeuroG1Params;

typedef struct {
	const char *name;
	double *value;          // a field of NeuroG1Params, or NULL for a network weight
	float *weight;          // an element of NeuroG1Weights, or NULL
	double min;
	double max;
	double default_value;
	bool integer;
} MiniNeuroG1ParamInfo_t;

// Parameters: the scalar fields above, then the weights nn_w0000 .. nn_wNNNN.
size_t MiniNeuroG1_ParamCount(void);
// Valid until the next call (weights share one entry).
const MiniNeuroG1ParamInfo_t *MiniNeuroG1_ParamInfo(size_t index);
// Sets a parameter by name, clamped to its range (and rounded if integer). False if unknown.
bool MiniNeuroG1_SetParam(const char *name, double value);
// Resets all scalar params and weights to built-in defaults.
void MiniNeuroG1_ResetParams(void);

#endif /* ALGORITHMS_INC_MININEUROG1PARAMS_HPP_ */
