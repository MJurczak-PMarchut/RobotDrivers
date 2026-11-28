/*
 * MiniNeuroG1Params.cpp
 *
 * Defaults and ranges of the miniNeuroG1 parameters (MiniNeuroG1Params.hpp).
 * Weight names use char name[12] ("nn_w%04u") so indices >= 1000 never truncate.
 */
#if defined(ROBOT_MINI_NEURO_G1) || defined(ROBOT_ALGO_SELECT)
#include "MiniNeuroG1Params.hpp"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const MiniNeuroG1Params_t kDefaults = {
	/* detection_distance_mm     */ 450,
	/* forward_band_mm           */ 76,
	/* tof_eval_timeout_ms       */ 30,
	/* tof_stale_ms              */ 60,
	/* sig_threshold_gain        */ 1.81216743,
	/* sig_threshold_cap         */ 19853,
	/* attack_speed              */ 0.843932595,
	/* turn_outer_speed          */ 0.997027994,
	/* turn_inner_speed          */ -0.280367351,
	/* search_spin_speed         */ 0.526142318,
	/* search2_speed             */ 0.786338367,
	/* oob_back_speed            */ 0.404957866,
	/* oob_turn_speed            */ 0.410835363,
	/* oob_stop_ms               */ 21,
	/* oob_back_ms               */ 178,
	/* oob_turn_ms               */ 76,
	/* search_strategy_change_ms */ 9522,
	/* search2_back_ms           */ 350,
	/* search2_turn_deg          */ 126.815868,
	/* rotation_timeout_ms       */ 279,
	/* pid_kp                    */ 0.03,
	/* pid_ki                    */ 0.04,
	/* pid_kd                    */ 0.00065,
	/* oob_turn_mode             */ 1,
	/* policy_mode               */ 0, // Default to teacher FSM until trained weights are embedded (set to 1 with trained weights)
	/* dagger_beta               */ 0.0,
	/* net_use_rear              */ 1,
	/* net_use_rec               */ 1,
	/* oob_mode                  */ 0,
	/* oob_back_min_ms           */ 90,
	/* oob_rear_stop_mm          */ 120,
	/* oob_grace_ms              */ 25,
	/* rear_turn_enable          */ 0,
	/* rear_dist_mm              */ 350,
	/* coll_turn_enable          */ 0,
	/* imu_mount_yaw_deg         */ 0.0,
};

MiniNeuroG1Params_t NeuroG1Params = kDefaults;

static struct NeuroG1WeightsInit {
	NeuroG1WeightsInit() { memcpy(NeuroG1Weights, kNeuroG1DefaultWeights, sizeof(NeuroG1Weights)); }
} s_weights_init;

#define NEUROG1_WEIGHT_LIMIT 8.0

#define P(field, lo, hi, isint) {#field, &NeuroG1Params.field, NULL, lo, hi, kDefaults.field, isint}
static const MiniNeuroG1ParamInfo_t kTable[] = {
	P(detection_distance_mm,     150,    600,   true),
	P(forward_band_mm,           10,     200,   true),
	P(tof_eval_timeout_ms,       20,     100,   true),
	P(tof_stale_ms,              45,     150,   true),
	P(sig_threshold_gain,        1.8,    4.0,   false),
	P(sig_threshold_cap,         1000,   30000, true),
	P(attack_speed,              0.4,    1.0,   false),
	P(turn_outer_speed,          0.3,    1.0,   false),
	P(turn_inner_speed,          -0.5,   1.0,   false),
	P(search_spin_speed,         0.3,    1.0,   false),
	P(search2_speed,             0.3,    1.0,   false),
	P(oob_back_speed,            0.4,    1.0,   false),
	P(oob_turn_speed,            0.3,    1.0,   false),
	P(oob_stop_ms,               0,      100,   true),
	P(oob_back_ms,               150,    600,   true),
	P(oob_turn_ms,               0,      400,   true),
	P(search_strategy_change_ms, 300,    10000, true),
	P(search2_back_ms,           100,    800,   true),
	P(search2_turn_deg,          15,     180,   false),
	P(rotation_timeout_ms,       50,     600,   true),
	P(pid_kp,                    0.0,    0.15,  false),
	P(pid_ki,                    0.0,    0.15,  false),
	P(pid_kd,                    0.0,    0.005, false),
	P(oob_turn_mode,             0,      1,     true),
	P(policy_mode,               0,      2,     true),
	P(dagger_beta,               0.0,    1.0,   false),
	P(net_use_rear,              0,      1,     true),
	P(net_use_rec,               0,      1,     true),
	P(oob_mode,                  0,      2,     true),
	P(oob_back_min_ms,           30,     300,   true),
	P(oob_rear_stop_mm,          50,     300,   true),
	P(oob_grace_ms,              0,      60,    true),
	P(rear_turn_enable,          0,      1,     true),
	P(rear_dist_mm,              100,    600,   true),
	P(coll_turn_enable,          0,      1,     true),
	P(imu_mount_yaw_deg,         -180.0, 180.0, false),
};
#undef P
#define TABLE_SIZE (sizeof(kTable) / sizeof(kTable[0]))

size_t MiniNeuroG1_ParamCount(void)
{
	return TABLE_SIZE + kNeuroG1Weights;
}

static void WeightName(size_t w, char name[12])
{
	snprintf(name, 12, "nn_w%04u", (unsigned)w);
}

const MiniNeuroG1ParamInfo_t *MiniNeuroG1_ParamInfo(size_t index)
{
	if (index < TABLE_SIZE)
	{
		return &kTable[index];
	}
	if (index >= TABLE_SIZE + kNeuroG1Weights)
	{
		return NULL;
	}
	static char name[12];
	static MiniNeuroG1ParamInfo_t weight;
	const size_t w = index - TABLE_SIZE;
	WeightName(w, name);
	weight = {name, NULL, &NeuroG1Weights[w], -NEUROG1_WEIGHT_LIMIT, NEUROG1_WEIGHT_LIMIT,
			(double)kNeuroG1DefaultWeights[w], false};
	return &weight;
}

bool MiniNeuroG1_SetParam(const char *name, double value)
{
	if (strncmp(name, "nn_w", 4) == 0)
	{
		char *end = NULL;
		const unsigned long w = strtoul(name + 4, &end, 10);
		char canonical[12];
		if (w < kNeuroG1Weights && end && *end == '\0')
		{
			WeightName(w, canonical);
			if (strcmp(canonical, name) == 0)
			{
				if (value < -NEUROG1_WEIGHT_LIMIT) value = -NEUROG1_WEIGHT_LIMIT;
				if (value > NEUROG1_WEIGHT_LIMIT) value = NEUROG1_WEIGHT_LIMIT;
				NeuroG1Weights[w] = (float)value;
				return true;
			}
		}
		return false;
	}
	for (size_t i = 0; i < TABLE_SIZE; i++)
	{
		const MiniNeuroG1ParamInfo_t *p = &kTable[i];
		if (strcmp(p->name, name) == 0)
		{
			if (value < p->min) value = p->min;
			if (value > p->max) value = p->max;
			*p->value = p->integer ? round(value) : value;
			return true;
		}
	}
	return false;
}

void MiniNeuroG1_ResetParams(void)
{
	NeuroG1Params = kDefaults;
	memcpy(NeuroG1Weights, kNeuroG1DefaultWeights, sizeof(NeuroG1Weights));
}
#endif
