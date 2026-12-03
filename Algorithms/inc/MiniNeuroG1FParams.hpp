/*
 * MiniNeuroG1FParams.hpp
 *
 * Run-time parameters of the miniNeuroG1F strategy (miniNeuroG1 against robots with flags):
 *  - the 24 V1 FSM parameters (reproducing miniNeuroV1 bit-for-bit in policy_mode 0 when
 *    rear_turn_enable = 0, coll_turn_enable = 0, oob_mode = 0);
 *  - G1 policy/DAgger/OOB/teacher/IMU-mount switches;
 *  - the anti-flag guard of the NEURAL policy (appended at the end; the defaults switch it
 *    off, so G1F with G1's parameters and weights plays bit for bit like miniNeuroG1);
 *  - the 273 Z2-equivariant CT-RNN weights nn_w0000 .. nn_w0272 (MiniNeuroG1FNet.hpp).
 */

#ifndef ALGORITHMS_INC_MININEUROG1FPARAMS_HPP_
#define ALGORITHMS_INC_MININEUROG1FPARAMS_HPP_

#include <stddef.h>

#include "MiniNeuroG1FNet.hpp"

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

	// miniNeuroG1F policy & network switches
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

	// Anti-flag guard (G1F only; post-processes the NEURAL policy's motor command).
	// A flag is a thin, bright, massless sheet next to the opponent's rear corners: it shows up
	// as a target off to one side (one front sensor, or both with very different distances),
	// draws the attacker past the body, and is passed without an IMU collision.
	// Rule 1/2, confirm before charging: while the front target is unconfirmed and farther than
	// flag_confirm_min_mm, the throttle is capped and the steer pushed towards the seen side,
	// so the robot turns until both sensors agree instead of charging the flag.
	double flag_confirm_throttle;     // max throttle (T in [-1, 1]) on an unconfirmed target; 1: off
	double flag_confirm_steer;        // min |steer| towards the seen side on an unconfirmed target; 0: off
	double flag_confirm_min_mm;       // [mm] the rule applies only to targets farther than this
	double flag_confirm_band_mm;      // [mm] both sensors see it but differ by more: unconfirmed too
	double flag_sig_min;              // the unconfirmed target needs sig margin >= this (0..1, bright = flag); 0: any
	// Rule 3, side guard: a target seen closer than pass_near_mm that vanishes from both front
	// sensors within pass_window_ms, without an IMU collision since, was passed (a flag or a
	// dodge): spin towards the side it was on for pass_turn_ms, before the opponent hits our side.
	double pass_turn_ms;              // [ms] spin length; 0: off
	double pass_turn_speed;           // spin wheel power; < 0 spins away from that side instead
	double pass_near_mm;              // [mm] "close" sighting
	double pass_window_ms;            // [ms] the target must vanish this soon after the close sighting
} MiniNeuroG1FParams_t;

extern MiniNeuroG1FParams_t NeuroG1FParams;

typedef struct {
	const char *name;
	double *value;          // a field of NeuroG1FParams, or NULL for a network weight
	float *weight;          // an element of NeuroG1FWeights, or NULL
	double min;
	double max;
	double default_value;
	bool integer;
} MiniNeuroG1FParamInfo_t;

// Parameters: the scalar fields above, then the weights nn_w0000 .. nn_wNNNN.
size_t MiniNeuroG1F_ParamCount(void);
// Valid until the next call (weights share one entry).
const MiniNeuroG1FParamInfo_t *MiniNeuroG1F_ParamInfo(size_t index);
// Sets a parameter by name, clamped to its range (and rounded if integer). False if unknown.
bool MiniNeuroG1F_SetParam(const char *name, double value);
// Resets all scalar params and weights to built-in defaults.
void MiniNeuroG1F_ResetParams(void);

#endif /* ALGORITHMS_INC_MININEUROG1FPARAMS_HPP_ */
