/*
 * MiniNeuroG1Helpers.hpp
 *
 * Internal header shared by miniNeuroG1.cpp and MiniNeuroG1Helpers.cpp:
 *  - Z2-equivariant 27-feature pipeline with hyperbolic proximity, valid-gated closing
 *    velocity (preserving history across stale dropouts), calibrated log2 signal margin,
 *    fixed s_fwd/attack_err, neutral det_side tie-breaking, signed robot-frame IMU with
 *    hardware (+Y fwd, +X left) vs host (+X fwd, +Y left) axis map, imu_mount_yaw_deg
 *    rotation, and stationary Calibrate() accelerometer tilt-tare;
 *  - NEURAL collision latching & clearing;
 *  - Upgraded teacher (policy_mode 0) and shadow-teacher DAgger (policy_mode 2);
 *  - Full static-state reset hook (NeuroG1ResetStaticState) for simfw_reset().
 */

#ifndef ALGORITHMS_INC_MININEUROG1HELPERS_HPP_
#define ALGORITHMS_INC_MININEUROG1HELPERS_HPP_

#include "MiniNeuroG1Params.hpp"
#include "MiniNeuroG1Net.hpp"

#include "cmsis_os2.h"
#include "osapi.h"
#include "osapi_mortal_thread.h"
#include "semphr.h"
#include "Adafruit_SSD1327.h"
#include "DirtyLogger.hpp"
#include "lsm6dso.hpp"
#include "vl53l1x.hpp"
#include "L9960T.hpp"
#include "HeadingPID.hpp"
#include "Algo.hpp"
#include "RobotHardware.hpp"
#include "Manoeuvre.hpp"
#include <cstring>

#define G1_DETECTION_DISTANCE (NeuroG1Params.detection_distance_mm)
#define G1_ROTATION_TIMEOUT   ((uint32_t)NeuroG1Params.rotation_timeout_ms)
#define G1_MAX_SIG_PER_SPAD   ((uint32_t)NeuroG1Params.sig_threshold_cap)
#define NEURO_G1_CALIBRATION_MS 150

#define G1_LINE_EVENT_BIT       ((EventBits_t)(1u << 20))
#define G1_TOF_FRONT_MASK       ((EventBits_t)((1u << 0) | (1u << 2)))
#define G1_TOF_EVAL_TIMEOUT_MS  ((uint32_t)NeuroG1Params.tof_eval_timeout_ms)
#define G1_TOF_STALE_MS         ((int32_t)NeuroG1Params.tof_stale_ms)
#define G1_TOF_TRACE_LOG_PERIOD_MS 20
#define G1_HEADING_PID_DEADBAND_DEG 15.0f

// Snapshot of validated ToF readings plus the exact sample tick read alongside each sensor
// (eliminates TOCTOU race between staleness check and history shift).
struct SensorDistancesG1_t {
	SensorDistances_t distances;
	uint32_t sample_tick[3]; // slot order: 0 = front-left, 1 = front-right, 2 = rear
};

namespace neuro_g1 {
typedef enum {
	CALIBRATE,
	WAIT_FOR_START,
	FIGHT,
	OUT_OF_BOUNDS,
	LOOK_FOR_OPPONENT_1,
	LOOK_FOR_OPPONENT_2,
	NEURAL,
	NOP
} State_t;

extern volatile bool lastDetOnLeft;
const char *StateName(State_t state);
void PID_CalibrateHeading(HeadingPID &pid, uint32_t maxDurationMs, float relayPower);
State_t LookForOpponent2(Robot *obj, Manoeuvre *m, bool opponent_detected);
} // namespace neuro_g1

class MiniNeuroG1 : public Robot
{
public:
	void PeriodCB(void) override;
	void PeriodicCheckCall(void) override;
	bool isOutOfBounds(void) override;
protected:
	void Calibrate(void) override;
	SensorDistances_t GetValidatedDistances(void) override;
	void begin(void) override;
	void loop(void) override;
	void end(void) override;
private:
	SensorDistancesG1_t GetValidatedDistancesG1(void);
	void FightAlgorithm(const SensorDistancesG1_t &snap);
	neuro_g1::State_t CheckStartCondition(neuro_g1::State_t eFSM_state);
	bool isOpponentDetectedG1(const SensorDistancesG1_t &snap);
	bool OobTurnLeft(void) const;

	// Per-instance FSM / periodic state (no function-local statics leaking across resets).
	neuro_g1::State_t eFSM_state_ = neuro_g1::CALIBRATE;
	bool direction_ack_ = false;
	TickType_t last_detection_tick_ = 0;
	bool opponent_detected_ = false;
	Manoeuvre manoeuvre_{};
	neuro_g1::State_t stepped_state_ = neuro_g1::NOP;
	bool run_again_ = false;
	TickType_t last_eval_tick_ = 0;
	neuro_g1::State_t last_logged_state_ = neuro_g1::CALIBRATE;

	// Adaptive OOB state
	bool oob_grace_active_ = false;
	TickType_t oob_grace_start_ = 0;
	TickType_t oob_back_start_ = 0;

	// Teacher rear-180 spin state
	bool rear_spin_active_ = false;
	float rear_spin_start_heading_ = 0.0f;
	TickType_t rear_spin_start_tick_ = 0;

	// PeriodicCheckCall state
	uint8_t call_count_ = 0;
	uint16_t flash_counter_ = 50;
	uint16_t current_fc_ = 100;
	bool periodic_init_ = false;
	uint32_t periodic_start_tick_ = 0;
	uint8_t diver_ = 0;
	uint8_t reset_counter_ = 0;
	bool line_prev_ = false;
};

// Motor routing (tracks executed command and supports shadow-teacher DAgger blending).
void NeuroG1SetMotors(float left, float right);
void NeuroG1BeginShadowStep(const float student_out[kNeuroG1Outputs], float beta);
void NeuroG1EndShadowStep(void);

// Sensor memory, IMU mapping/tare, features, neural step, and teacher recording.
void NeuroG1InitImuTransform(void);
void NeuroG1ReadRawAccel(float &ax_raw, float &ay_raw);
void NeuroG1ReadRobotAccel(float &ax_r, float &ay_r);
void NeuroG1SetAccelBias(float bias_fwd, float bias_lat);
void NeuroG1UpdateMemory(const SensorDistancesG1_t &snap);
void NeuroG1MatchStarted(void);
void NeuroG1LineSeen(bool left, bool right);
void NeuroG1SampleCollisionPeak(void);
void NeuroG1CollisionSeen(bool front_det);
void NeuroG1ResetFightState(void);
void NeuroG1Features(float in[kNeuroG1BaseInputs]);
float NeuroG1ConsumeStepDtMs(void);
void NeuroG1Step(Robot *obj);
void NeuroG1RecordTeacher(const float in[kNeuroG1BaseInputs], bool use_shadow_label);

// Resets every static in miniNeuroG1.cpp, MiniNeuroG1Helpers.cpp, MiniNeuroG1Net.cpp,
// and MiniNeuroG1Params.cpp (called by simfw_reset()).
void NeuroG1ResetHelpersState(void);
void NeuroG1ResetStaticState(void);

#endif /* ALGORITHMS_INC_MININEUROG1HELPERS_HPP_ */
