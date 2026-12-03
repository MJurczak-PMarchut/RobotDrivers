/*
 * MiniNeuroG1FHelpers.cpp
 *
 * Sensing, IMU mapping + tilt-tare, Z2-equivariant 27-feature pipeline, teacher FSM
 * helpers, shadow-teacher DAgger blending, and static-state reset for miniNeuroG1F.
 */
#include "cmsis_os2.h"
#include "osapi.h"
#include "portmacro.h"
#include "stm32h7xx_hal.h"
#include <cmath>
#include <stdio.h>
#include <string.h>
#if defined(ROBOT_MINI_NEURO_G1F) || defined(ROBOT_ALGO_SELECT)
#include "MiniNeuroG1FHelpers.hpp"
using namespace neuro_g1f;

namespace {

constexpr float kFarMm = 1000.0f;
constexpr uint16_t kFarMmU16 = 1000u;
constexpr float kProxD0Mm = 150.0f;
constexpr float kVelScale = 0.05f;
constexpr int32_t kMaxVelDtMs = 250;
constexpr float kDegToRad = 0.017453292519943295f;

struct NeuroG1FHelperState {
	// isOpponentDetectedG1F state
	bool sensor_detected_item[2] = {false, false};
	bool was_previously_detected = false;
	bool was_stale[2] = {false, false};
	uint32_t last_trace_tick = 0;

	// CheckStartCondition state
	bool start_condition_prev = false;
#ifdef DEBUG_SCREEN
	bool was_enabled = false;
#endif

	// FightAlgorithm state
	bool fight_forward_det = false;
	const char *last_fight_move = nullptr;

	// Executed motor command (previous-command inputs & policy_mode=0 teacher label)
	float cmd_left = 0.0f;
	float cmd_right = 0.0f;

	// Shadow-teacher DAgger (policy_mode=2) capture state
	bool shadow_active = false;
	bool shadow_wrote_cmd = false;
	float shadow_student_l = 0.0f;
	float shadow_student_r = 0.0f;
	float shadow_beta = 0.0f;
	float teacher_cmd_left = 0.0f;
	float teacher_cmd_right = 0.0f;

	// ToF slot memory: 0 = FL, 1 = FR, 2 = RR
	// Prior valid history is preserved across transient stale dropouts.
	float prox_curr[3] = {0.0f, 0.0f, 0.0f};
	float prox_prev[3] = {0.0f, 0.0f, 0.0f};
	bool valid_curr[3] = {false, false, false};
	bool valid_prev[3] = {false, false, false};
	uint32_t tick_curr[3] = {0, 0, 0};
	uint32_t tick_prev[3] = {0, 0, 0};
	bool have_sample[3] = {false, false, false};
	bool stale[3] = {true, true, true};
	float sig_margin[3] = {0.0f, 0.0f, 0.0f};
	float vel[3] = {0.0f, 0.0f, 0.0f};

	// Detection memory
	bool det_valid = false;
	TickType_t det_tick = 0;
	float det_side = 0.0f;
	float det_heading = 0.0f;

	// Match start memory
	bool started = false;
	TickType_t start_tick = 0;
	float start_dir = -1.0f;

	// Line memory
	bool line_valid = false;
	TickType_t line_tick = 0;
	float line_side = 0.0f;
	float line_heading = 0.0f;

	// Forward attack heading latch (fixed: requires both front sensors detecting)
	bool fwd_known = false;
	bool fwd = false;
	float fwd_heading = 0.0f;

	// IMU collision memory
	bool coll_valid = false;
	TickType_t coll_tick = 0;
	bool coll_was_blind = false;
	float coll_side_latched = 0.0f;
	bool coll_peak_latched = false;
	float coll_peak_ay = 0.0f;

	// Stationary Calibrate() accelerometer tilt-tare bias & imu_mount_yaw_deg transform
	float accel_bias_fwd = 0.0f;
	float accel_bias_lat = 0.0f;
	float imu_cos = 1.0f;
	float imu_sin = 0.0f;

	// CT-RNN dt tracking & NN trace log limiter
	bool have_step_tick = false;
	TickType_t last_step_tick = 0;
	uint32_t nn_trace_tick = 0;

	// Anti-flag guard (G1F): this pass's front detections and the side guard state.
	bool front_det[2] = {false, false};       // 0 = FL, 1 = FR (as s_fwd: fresh, below detection distance)
	uint16_t front_mm[2] = {kFarMmU16, kFarMmU16};
	bool pass_close_valid = false;            // a close sighting the side guard has not used yet
	TickType_t pass_close_tick = 0;
	float pass_close_side = 0.0f;             // +1 left, -1 right, 0 straight ahead
	bool pass_spin_active = false;
	TickType_t pass_spin_end = 0;
	float pass_spin_side = 0.0f;
};

static NeuroG1FHelperState s_h{};

static inline float Clip1(float x)
{
	return (x > 1.0f) ? 1.0f : (x < -1.0f) ? -1.0f : x;
}

static inline float Clamp01(float x)
{
	return (x > 1.0f) ? 1.0f : (x < 0.0f) ? 0.0f : x;
}

static inline float HyperbolicProx(uint16_t raw_mm)
{
	if (raw_mm >= kFarMmU16)
	{
		return 0.0f;
	}
	const float d = (float)raw_mm;
	return Clamp01((kProxD0Mm * (kFarMm - d)) / (kFarMm * (d + kProxD0Mm)));
}

static inline float CalibratedSigMargin(uint16_t sig, uint16_t thresh)
{
	if (sig <= thresh)
	{
		return 0.0f;
	}
	const float denom = (thresh > 0u) ? (float)thresh : 1.0f;
	const float ratio = (float)sig / denom;
	return Clamp01(log2f(ratio) / 4.0f);
}

} // namespace

void NeuroG1FResetHelpersState(void)
{
	s_h = NeuroG1FHelperState{};
}

bool MiniNeuroG1F::isOutOfBounds(void)
{
	const bool out = Robot::isOutOfBounds();
	if (out)
	{
		NeuroG1FLineSeen(LineDetOnLeft(), LineDetOnRight());
	}
	return out;
}

SensorDistancesG1F_t MiniNeuroG1F::GetValidatedDistancesG1F(void)
{
	SensorDistancesG1F_t snap{};
	ToFReading_t *readings[] = {&snap.distances.left, &snap.distances.rear, &snap.distances.right};
	// Map Sensors[] index (0=FL, 1=RR, 2=FR) to slot index (0=FL, 1=FR, 2=RR).
	static const uint8_t kSensorToSlot[3] = {0, 2, 1};
	static_assert(std::size(readings) == std::size(Sensors));
	const uint32_t now = HAL_GetTick();
	for (std::size_t sensor = 0; sensor < std::size(Sensors); sensor++)
	{
		ToFReading_t &r = *readings[sensor];
		const uint32_t sample_tick = Sensors[sensor].GetLastSampleTick();
		snap.sample_tick[kSensorToSlot[sensor]] = sample_tick;
		r.stale = (int32_t)(now - sample_tick) > G1F_TOF_STALE_MS;
		r.raw = Sensors[sensor].GetDistance();
		r.sig = Sensors[sensor].GetResult().SigPerSPAD;
		r.filtered = (!r.stale && r.sig > SigPerSPADThreshold[sensor]) ? r.raw : (uint16_t)(G1F_DETECTION_DISTANCE + 100);
	}
	return snap;
}

SensorDistances_t MiniNeuroG1F::GetValidatedDistances(void)
{
	return GetValidatedDistancesG1F().distances;
}

bool MiniNeuroG1F::isOpponentDetectedG1F(const SensorDistancesG1F_t &snap)
{
	char sensor_message[128] = {0};
	const SensorDistances_t &distances = snap.distances;
	if (distances.left.stale != s_h.was_stale[0] || distances.right.stale != s_h.was_stale[1])
	{
		sprintf(sensor_message, "ToF front stale: L=%u R=%u", distances.left.stale, distances.right.stale);
		logger.Log(sensor_message, LOGLEVEL_INFO);
		s_h.was_stale[0] = distances.left.stale;
		s_h.was_stale[1] = distances.right.stale;
	}
	const uint32_t now = HAL_GetTick();
	const bool log_trace = (now - s_h.last_trace_tick) >= G1F_TOF_TRACE_LOG_PERIOD_MS;
	if (log_trace)
	{
		s_h.last_trace_tick = now;
		sprintf(sensor_message,
		        "ToF:\n\r[0]=%u\n\r[1]=%u\n\rf[0]=%u\n\rf[1]=%u\n\rs[0]=%u\n\rs[1]=%u\n\r"
		        "[2]=%u\n\rf[2]=%u\n\rs[2]=%u\n\r",
		        distances.left.raw, distances.right.raw,
		        distances.left.filtered, distances.right.filtered,
		        distances.left.sig, distances.right.sig,
		        distances.rear.raw, distances.rear.filtered, distances.rear.sig);
		logger.Log(sensor_message, LOGLEVEL_TRACE);
	}
#ifdef DEBUG_SCREEN
	sprintf(sensor_message, "L=%u  ", distances.left.filtered);
	StatsBox[0].printstat(sensor_message, "L");
	sprintf(sensor_message, "P=%u  ", distances.right.filtered);
	StatsBox[0].printstat(sensor_message, "P");
	sprintf(sensor_message, "T=%u  ", distances.rear.raw);
	StatsBox[0].printstat(sensor_message, "T");
#endif
	s_h.sensor_detected_item[0] = distances.left.filtered < G1F_DETECTION_DISTANCE;
	s_h.sensor_detected_item[1] = distances.right.filtered < G1F_DETECTION_DISTANCE;
	const bool detected = s_h.sensor_detected_item[0] || s_h.sensor_detected_item[1];

	if (s_h.was_previously_detected != detected)
	{
		logger.Log(detected ? "Opponent Detected" : "No Oponnent", LOGLEVEL_INFO);
	}
	if (log_trace)
	{
		sprintf(sensor_message, "Orientation:\n\rx=%.2f\n\ry=%.2f\n\rz=%.2f\n\r",
		        IMU.GetAngularOrientationForAxis(0),
		        IMU.GetAngularOrientationForAxis(1),
		        IMU.GetAngularOrientationForAxis(2));
		logger.Log(sensor_message, LOGLEVEL_TRACE);
	}

	s_h.was_previously_detected = detected;
	return detected;
}

const char *neuro_g1f::StateName(State_t state)
{
	static const char *names[] = {
		"CALIBRATE", "WAIT_FOR_START", "FIGHT", "OUT_OF_BOUNDS",
		"LOOK_FOR_OPPONENT_1", "LOOK_FOR_OPPONENT_2", "NEURAL"
	};
	static_assert(std::size(names) == static_cast<std::size_t>(NOP), "StateName: one name per state before NOP");
	return (static_cast<std::size_t>(state) < std::size(names)) ? names[state] : "UNKNOWN";
}

State_t MiniNeuroG1F::CheckStartCondition(State_t eFSM_state)
{
	State_t retval = eFSM_state;
	if (eFSM_state == CALIBRATE)
	{
		return eFSM_state;
	}
	const bool start_condition = HAL_GPIO_ReadPin(START_GPIO_Port, START_Pin);
	if (start_condition != s_h.start_condition_prev)
	{
		logger.Log(start_condition ? " Start Condition Set" : " Start Condition Reset ", LOGLEVEL_INFO);
		if (!start_condition)
		{
#ifdef DEBUG_SCREEN
			if (s_h.was_enabled)
			{
				display.setCursor(42, 0);
				display.println("State: Disabled");
			}
#endif
			this->SetFlashPeriodMS(1000);
			MOTOR_CONTROLLERS[MOTOR_LEFT].Disable();
			MOTOR_CONTROLLERS[MOTOR_RIGHT].Disable();
			retval = WAIT_FOR_START;
		}
		else
		{
			if (eFSM_state == WAIT_FOR_START)
			{
#ifdef DEBUG_SCREEN
				display.setCursor(42, 0);
				display.println("State: FIGHT!!!");
#endif
			}
			MOTOR_CONTROLLERS[MOTOR_LEFT].Enable();
			MOTOR_CONTROLLERS[MOTOR_RIGHT].Enable();
#ifdef DEBUG_SCREEN
			s_h.was_enabled = true;
#endif
			retval = (eFSM_state == WAIT_FOR_START) ? FIGHT : eFSM_state;
		}
	}
	s_h.start_condition_prev = start_condition;
	return retval;
}

namespace neuro_g1f {

void PID_CalibrateHeading(HeadingPID &pid, uint32_t maxDurationMs, float relayPower)
{
	const uint8_t targetHalfCycles = 10;
	const float targetAngle = (float)IMU.GetAngularOrientationForAxis(2);

	const TickType_t startTick = xTaskGetTickCount();
	TickType_t lastCrossingTick = startTick;
	float peakAmplitude = 0.0f;
	float amplitudeSum = 0.0f;
	uint32_t halfPeriodSum = 0;
	uint8_t halfCycles = 0;
	bool firstCrossingSeen = false;
	bool relayHigh = true;

	while ((xTaskGetTickCount() - startTick) < pdMS_TO_TICKS(maxDurationMs) && halfCycles < targetHalfCycles)
	{
		const float currentAngle = (float)IMU.GetAngularOrientationForAxis(2);
		const float error = HeadingPID::WrapAngleDeg180(targetAngle - currentAngle);

		const float absError = (error < 0.0f) ? -error : error;
		if (absError > peakAmplitude)
		{
			peakAmplitude = absError;
		}

		bool relayFlipped = false;
		if (relayHigh && error < -G1F_HEADING_PID_DEADBAND_DEG)
		{
			relayHigh = false;
			relayFlipped = true;
		}
		else if (!relayHigh && error > G1F_HEADING_PID_DEADBAND_DEG)
		{
			relayHigh = true;
			relayFlipped = true;
		}

		if (relayFlipped)
		{
			const TickType_t now = xTaskGetTickCount();
			if (firstCrossingSeen)
			{
				halfPeriodSum += (now - lastCrossingTick);
				amplitudeSum += peakAmplitude;
				halfCycles++;
			}
			firstCrossingSeen = true;
			lastCrossingTick = now;
			peakAmplitude = 0.0f;
		}

		if (relayHigh)
		{
			NeuroG1FSetMotors(-relayPower, relayPower);
		}
		else
		{
			NeuroG1FSetMotors(relayPower, -relayPower);
		}
		vTaskDelay(pdMS_TO_TICKS(10));
	}

	NeuroG1FSetMotors(0.0f, 0.0f);

	if (halfCycles == 0)
	{
		return;
	}

	const float averageAmplitudeDeg = amplitudeSum / halfCycles;
	const float periodS = 2.0f * ((float)halfPeriodSum / halfCycles) / 1000.0f;
	if (averageAmplitudeDeg <= 0.0f || periodS <= 0.0f)
	{
		return;
	}

	const float Ku = (4.0f * relayPower) / (3.14159265f * averageAmplitudeDeg);
	const float Tu = periodS;
	const float tunedKp = 0.6f * Ku;
	const float tunedKi = 1.2f * Ku / Tu;
	const float tunedKd = 0.075f * Ku * Tu;
	pid.SetGains(tunedKp, tunedKi, tunedKd);
	char string[100] = {0};
	sprintf(string, "\n\rP= %f\n\rI= %f\n\rD= %f\n\r", tunedKp, tunedKi, tunedKd);
	logger.Log(string, LOGLEVEL_TRACE);
}

} // namespace neuro_g1f

void NeuroG1FResetFightState(void)
{
	s_h.fight_forward_det = false;
}

void MiniNeuroG1F::FightAlgorithm(const SensorDistancesG1F_t &snap)
{
	const uint16_t sensor_left = snap.distances.left.filtered;
	const uint16_t sensor_right = snap.distances.right.filtered;
	this->SetFlashPeriodMS(100);
	const bool fwd_det_tmp = (abs((int)sensor_left - (int)sensor_right) < NeuroG1FParams.forward_band_mm);
	if (fwd_det_tmp != s_h.fight_forward_det)
	{
		this->SetTargetHeading((float)IMU.GetAngularOrientationForAxis(2));
	}
	s_h.fight_forward_det = fwd_det_tmp;
	const char *fight_move;
	if (s_h.fight_forward_det)
	{
		const float heading_correction = this->GetHeadingCorrection((float)(1.0 - NeuroG1FParams.attack_speed));
		NeuroG1FSetMotors((float)(NeuroG1FParams.attack_speed - heading_correction),
		                 (float)(NeuroG1FParams.attack_speed + heading_correction));
		fight_move = "ATTACK FWD";
	}
	else if (sensor_left < sensor_right)
	{
		NeuroG1FSetMotors((float)NeuroG1FParams.turn_inner_speed, (float)NeuroG1FParams.turn_outer_speed);
		lastDetOnLeft = true;
		fight_move = "TURN LEFT";
	}
	else
	{
		NeuroG1FSetMotors((float)NeuroG1FParams.turn_outer_speed, (float)NeuroG1FParams.turn_inner_speed);
		lastDetOnLeft = false;
		fight_move = "TURN RIGHT";
	}

	if (fight_move != s_h.last_fight_move)
	{
		char fight_message[100];
		sprintf(fight_message, "Fight: %s L=%u R=%u", fight_move, sensor_left, sensor_right);
		logger.Log(fight_message, LOGLEVEL_INFO);
		s_h.last_fight_move = fight_move;
	}
}

#define G1F_SEARCH2_BACK_MS  ((uint32_t)NeuroG1FParams.search2_back_ms)
#define G1F_SEARCH2_TURN_DEG (NeuroG1FParams.search2_turn_deg)
enum { G1F_SEARCH2_BACK = MANOEUVRE_IDLE + 1, G1F_SEARCH2_TURN };

namespace neuro_g1f {

State_t LookForOpponent2(Robot *obj, Manoeuvre *m, bool opponent_detected)
{
	obj->SetFlashPeriodMS(500);
	switch (m->phase)
	{
	case MANOEUVRE_IDLE:
		if (opponent_detected)
		{
			return FIGHT;
		}
		if (obj->isOutOfBounds())
		{
			char search_message[100];
			sprintf(search_message, "Search2: edge hit, backing off, rotate %s",
			        lastDetOnLeft ? "LEFT" : "RIGHT");
			logger.Log(search_message, LOGLEVEL_INFO);
			NeuroG1FSetMotors((float)(-NeuroG1FParams.search2_speed), (float)(-NeuroG1FParams.search2_speed));
			m->EnterPhase(G1F_SEARCH2_BACK, G1F_SEARCH2_BACK_MS);
		}
		else
		{
			NeuroG1FSetMotors((float)NeuroG1FParams.search2_speed, (float)NeuroG1FParams.search2_speed);
		}
		break;
	case G1F_SEARCH2_BACK:
		if (m->PhaseDone())
		{
			m->start_heading = (float)IMU.GetAngularOrientationForAxis(2);
			if (lastDetOnLeft)
				NeuroG1FSetMotors((float)(-NeuroG1FParams.search2_speed), (float)NeuroG1FParams.search2_speed);
			else
				NeuroG1FSetMotors((float)NeuroG1FParams.search2_speed, (float)(-NeuroG1FParams.search2_speed));
			m->EnterPhase(G1F_SEARCH2_TURN, G1F_ROTATION_TIMEOUT);
		}
		break;
	case G1F_SEARCH2_TURN:
	{
		if (opponent_detected)
		{
			m->End();
			if (lastDetOnLeft)
				NeuroG1FSetMotors((float)NeuroG1FParams.search2_speed, (float)(-NeuroG1FParams.search2_speed));
			else
				NeuroG1FSetMotors((float)(-NeuroG1FParams.search2_speed), (float)NeuroG1FParams.search2_speed);
			return FIGHT;
		}
		const float turned = fabsf(HeadingPID::WrapAngleDeg180(
			(float)IMU.GetAngularOrientationForAxis(2) - m->start_heading));
		if (turned >= G1F_SEARCH2_TURN_DEG)
		{
			NeuroG1FSetMotors((float)NeuroG1FParams.search2_speed, (float)NeuroG1FParams.search2_speed);
			m->End();
		}
		else if (m->PhaseDone())
		{
			m->End();
		}
	}
	break;
	default:
		m->End();
		break;
	}
	return LOOK_FOR_OPPONENT_2;
}

} // namespace neuro_g1f

void MiniNeuroG1F::Calibrate(void)
{
	const TickType_t start_time = xTaskGetTickCount();
	double accel_sum_fwd = 0.0;
	double accel_sum_lat = 0.0;
	uint32_t accel_samples = 0;

	while ((xTaskGetTickCount() - start_time) < NEURO_G1F_CALIBRATION_MS)
	{
		xEventGroupWaitBits(ToF_Sensor::GetEventHandle(), TOF_EVENT_MASK, pdTRUE, pdTRUE, 30);
		const VL53L1X_Result_t result_left = Sensors[0].GetResult();
		const VL53L1X_Result_t result_right = Sensors[2].GetResult();
		const VL53L1X_Result_t result_rear = Sensors[1].GetResult();
		SigPerSPADThreshold[0] = (SigPerSPADThreshold[0] < result_left.SigPerSPAD) ? result_left.SigPerSPAD : SigPerSPADThreshold[0];
		SigPerSPADThreshold[2] = (SigPerSPADThreshold[2] < result_right.SigPerSPAD) ? result_right.SigPerSPAD : SigPerSPADThreshold[2];
		SigPerSPADThreshold[1] = (SigPerSPADThreshold[1] < result_rear.SigPerSPAD) ? result_rear.SigPerSPAD : SigPerSPADThreshold[1];

		// Accumulate stationary accelerometer reading to tare chassis pitch gravity projection.
		float ax_raw = 0.0f;
		float ay_raw = 0.0f;
		NeuroG1FReadRawAccel(ax_raw, ay_raw);
		if (std::isfinite(ax_raw) && std::isfinite(ay_raw))
		{
			accel_sum_fwd += (double)ax_raw;
			accel_sum_lat += (double)ay_raw;
			accel_samples++;
		}
	}

	if (accel_samples == 0)
	{
		float ax_raw = 0.0f;
		float ay_raw = 0.0f;
		NeuroG1FReadRawAccel(ax_raw, ay_raw);
		if (std::isfinite(ax_raw) && std::isfinite(ay_raw))
		{
			accel_sum_fwd = (double)ax_raw;
			accel_sum_lat = (double)ay_raw;
			accel_samples = 1;
		}
	}

	const float bias_fwd = (accel_samples > 0) ? (float)(accel_sum_fwd / (double)accel_samples) : 0.0f;
	const float bias_lat = (accel_samples > 0) ? (float)(accel_sum_lat / (double)accel_samples) : 0.0f;
	NeuroG1FSetAccelBias(bias_fwd, bias_lat);

	for (std::size_t sensor = 0; sensor < std::size(SigPerSPADThreshold); sensor++)
	{
		const uint32_t threshold = (uint32_t)lround(SigPerSPADThreshold[sensor] * NeuroG1FParams.sig_threshold_gain);
		SigPerSPADThreshold[sensor] = (uint16_t)((threshold < G1F_MAX_SIG_PER_SPAD) ? threshold : G1F_MAX_SIG_PER_SPAD);
	}

	char calib_message[120];
	sprintf(calib_message, "Calib SigPerSPAD thresholds L=%u R=%u B=%u",
	        SigPerSPADThreshold[0], SigPerSPADThreshold[2], SigPerSPADThreshold[1]);
	logger.Log(calib_message, LOGLEVEL_INFO);
	sprintf(calib_message, "Calib IMU accel bias fwd=%.4fg lat=%.4fg n=%lu",
	        bias_fwd, bias_lat, (unsigned long)accel_samples);
	logger.Log(calib_message, LOGLEVEL_INFO);
	logger.Log("--- CALIBRATION Completed ---", LOGLEVEL_INFO);
#ifdef DEBUG_SCREEN
	display.clearDisplay();
	_stat_draw_bounding_boxes();
	StatsBox[0].draw_all();
	StatsBox[1].draw_all();
	StatsBox[2].draw_all();
	StatsBox[3].draw_all();
	DrawLogInfo();   // which log file this run writes
	StatsBox[2].draw_glyph(kGlyphMiniNeuroG1F);
	StatsBox[1].print_wrapped("AAAAA!!! Napierdalać!!!");
#endif
}

/*
 * Motor routing & shadow-teacher DAgger blending
 */

void NeuroG1FBeginShadowStep(const float student_out[kNeuroG1FOutputs], float beta)
{
	s_h.shadow_active = true;
	s_h.shadow_wrote_cmd = false;
	s_h.shadow_student_l = student_out[0];
	s_h.shadow_student_r = student_out[1];
	s_h.shadow_beta = Clamp01(beta);
}

void NeuroG1FEndShadowStep(void)
{
	if (s_h.shadow_active && !s_h.shadow_wrote_cmd)
	{
		// Teacher kept its previous manoeuvre motor command; still apply blended command.
		const float b = s_h.shadow_beta;
		const float exec_l = Clip1(b * s_h.teacher_cmd_left + (1.0f - b) * s_h.shadow_student_l);
		const float exec_r = Clip1(b * s_h.teacher_cmd_right + (1.0f - b) * s_h.shadow_student_r);
		s_h.cmd_left = exec_l;
		s_h.cmd_right = exec_r;
		MCInterface::SetMotorsPower(exec_l, exec_r);
	}
	s_h.shadow_active = false;
}

void NeuroG1FSetMotors(float left, float right)
{
	if (s_h.shadow_active)
	{
		s_h.teacher_cmd_left = left;
		s_h.teacher_cmd_right = right;
		s_h.shadow_wrote_cmd = true;
		const float b = s_h.shadow_beta;
		const float exec_l = Clip1(b * left + (1.0f - b) * s_h.shadow_student_l);
		const float exec_r = Clip1(b * right + (1.0f - b) * s_h.shadow_student_r);
		s_h.cmd_left = exec_l;
		s_h.cmd_right = exec_r;
		MCInterface::SetMotorsPower(exec_l, exec_r);
		return;
	}
	s_h.cmd_left = left;
	s_h.cmd_right = right;
	s_h.teacher_cmd_left = left;
	s_h.teacher_cmd_right = right;
	MCInterface::SetMotorsPower(left, right);
}

/*
 * IMU axis mapping, tilt-tare & rotation
 */

void NeuroG1FInitImuTransform(void)
{
	const float rad = (float)NeuroG1FParams.imu_mount_yaw_deg * kDegToRad;
	s_h.imu_cos = cosf(rad);
	s_h.imu_sin = sinf(rad);
}

void NeuroG1FReadRawAccel(float &ax_raw, float &ay_raw)
{
#if defined(SUMOSIM_HOST)
	// Simulator SimSample() places robot-frame (forward, left) into axes (0, 1).
	ax_raw = (float)IMU.GetAccelerationForAxis(0);
	ay_raw = (float)IMU.GetAccelerationForAxis(1);
#else
	// Physical MiniSumoV2 PCB: LSM6DSO +Y (axis 1) = forward, +X (axis 0) = left.
	ax_raw = (float)IMU.GetAccelerationForAxis(1);
	ay_raw = (float)IMU.GetAccelerationForAxis(0);
#endif
}

void NeuroG1FSetAccelBias(float bias_fwd, float bias_lat)
{
	s_h.accel_bias_fwd = bias_fwd;
	s_h.accel_bias_lat = bias_lat;
}

void NeuroG1FReadRobotAccel(float &ax_r, float &ay_r)
{
	float ax_raw = 0.0f;
	float ay_raw = 0.0f;
	NeuroG1FReadRawAccel(ax_raw, ay_raw);
	const float ax_tared = ax_raw - s_h.accel_bias_fwd;
	const float ay_tared = ay_raw - s_h.accel_bias_lat;
	ax_r = s_h.imu_cos * ax_tared - s_h.imu_sin * ay_tared;
	ay_r = s_h.imu_sin * ax_tared + s_h.imu_cos * ay_tared;
}

/*
 * Anti-flag guard (G1F)
 */

// Remembers this pass's front detections and the last close sighting (side guard, rule 3).
static void NeuroG1FTrackFrontTarget(const SensorDistancesG1F_t &snap, bool left_det, bool right_det)
{
	s_h.front_det[0] = left_det;
	s_h.front_det[1] = right_det;
	s_h.front_mm[0] = snap.distances.left.filtered;
	s_h.front_mm[1] = snap.distances.right.filtered;
	if (!left_det && !right_det)
	{
		return;
	}
	const int left_mm = left_det ? (int)snap.distances.left.filtered : (int)kFarMmU16;
	const int right_mm = right_det ? (int)snap.distances.right.filtered : (int)kFarMmU16;
	const int near_mm = (left_mm < right_mm) ? left_mm : right_mm;
	if (near_mm < (int)NeuroG1FParams.pass_near_mm)
	{
		s_h.pass_close_valid = true;
		s_h.pass_close_tick = xTaskGetTickCount();
		s_h.pass_close_side = (left_mm < right_mm) ? 1.0f : (right_mm < left_mm) ? -1.0f : 0.0f;
	}
}

static void NeuroG1FResetFlagGuard(void)
{
	s_h.pass_close_valid = false;
	s_h.pass_spin_active = false;
}

// Rule 3: spins towards a close target that vanished from both front sensors without an IMU
// collision since its last close sighting (passed a flag, or the opponent stepped aside).
// True while it drives the motors (out[] set).
static bool NeuroG1FSideGuard(float out[kNeuroG1FOutputs])
{
	const TickType_t now = xTaskGetTickCount();
	if (s_h.front_det[0] || s_h.front_det[1])
	{
		s_h.pass_spin_active = false;   // the target is back in view: the network takes over
		return false;
	}
	if (!s_h.pass_spin_active && s_h.pass_close_valid)
	{
		s_h.pass_close_valid = false;   // one spin per close sighting
		const bool soon = (now - s_h.pass_close_tick) <= pdMS_TO_TICKS((uint32_t)NeuroG1FParams.pass_window_ms);
		const bool hit_since = s_h.coll_valid && (int32_t)(s_h.coll_tick - s_h.pass_close_tick) >= 0;
		if (soon && !hit_since)
		{
			s_h.pass_spin_active = true;
			s_h.pass_spin_end = now + pdMS_TO_TICKS((uint32_t)NeuroG1FParams.pass_turn_ms);
			s_h.pass_spin_side = (s_h.pass_close_side != 0.0f) ? s_h.pass_close_side : (lastDetOnLeft ? 1.0f : -1.0f);
		}
	}
	if (!s_h.pass_spin_active)
	{
		return false;
	}
	if ((int32_t)(now - s_h.pass_spin_end) >= 0)
	{
		s_h.pass_spin_active = false;
		return false;
	}
	const float spin = (float)NeuroG1FParams.pass_turn_speed;   // < 0: away from that side
	out[0] = (s_h.pass_spin_side > 0.0f) ? -spin : spin;
	out[1] = (s_h.pass_spin_side > 0.0f) ? spin : -spin;
	return true;
}

// Rules 1/2: a front target seen by one sensor only, or by both at very different distances,
// farther than flag_confirm_min_mm (and bright enough, flag_sig_min) is unconfirmed: cap the
// throttle and turn towards it until both sensors agree. Changes out[] only when a limit bites.
static void NeuroG1FConfirmTarget(float out[kNeuroG1FOutputs])
{
	const bool left = s_h.front_det[0];
	const bool right = s_h.front_det[1];
	int slot = -1;
	if (left != right)
	{
		slot = left ? 0 : 1;
	}
	else if (left && right &&
	         abs((int)s_h.front_mm[0] - (int)s_h.front_mm[1]) > (int)NeuroG1FParams.flag_confirm_band_mm)
	{
		slot = (s_h.front_mm[0] < s_h.front_mm[1]) ? 0 : 1;
	}
	if (slot < 0 || (int)s_h.front_mm[slot] <= (int)NeuroG1FParams.flag_confirm_min_mm ||
	    s_h.sig_margin[slot] < (float)NeuroG1FParams.flag_sig_min)
	{
		return;
	}
	const float side = (slot == 0) ? 1.0f : -1.0f;   // +1: target on the left, turn left (steer > 0)
	const float cap = (float)NeuroG1FParams.flag_confirm_throttle;
	const float steer_min = (float)NeuroG1FParams.flag_confirm_steer;
	float throttle = 0.5f * (out[0] + out[1]);
	float steer = 0.5f * (out[1] - out[0]);
	bool changed = false;
	if (throttle > cap)
	{
		throttle = cap;
		changed = true;
	}
	if (steer_min > 0.0f && side * steer < steer_min)
	{
		steer = side * steer_min;
		changed = true;
	}
	if (changed)
	{
		out[0] = Clip1(throttle - steer);
		out[1] = Clip1(throttle + steer);
	}
}

void NeuroG1FFlagGuard(float out[kNeuroG1FOutputs])
{
	if (NeuroG1FParams.pass_turn_ms >= 0.5 && NeuroG1FSideGuard(out))
	{
		return;
	}
	if (NeuroG1FParams.flag_confirm_throttle < 1.0 || NeuroG1FParams.flag_confirm_steer > 0.0)
	{
		NeuroG1FConfirmTarget(out);
	}
}

/*
 * Sensor memory & 27-feature extraction
 */

void NeuroG1FUpdateMemory(const SensorDistancesG1F_t &snap)
{
	const ToFReading_t *slot_reading[3] = {
		&snap.distances.left,
		&snap.distances.right,
		&snap.distances.rear
	};
	const uint16_t slot_thresh[3] = {
		SigPerSPADThreshold[0],
		SigPerSPADThreshold[2],
		SigPerSPADThreshold[1]
	};

	// Fixed s_fwd: requires BOTH front sensors validly detecting within DETECTION_DISTANCE.
	const bool left_det = !snap.distances.left.stale && snap.distances.left.filtered < G1F_DETECTION_DISTANCE;
	const bool right_det = !snap.distances.right.stale && snap.distances.right.filtered < G1F_DETECTION_DISTANCE;
	const bool fwd = left_det && right_det &&
		(abs((int)snap.distances.left.filtered - (int)snap.distances.right.filtered) < (int)NeuroG1FParams.forward_band_mm);
	if (!s_h.fwd_known || fwd != s_h.fwd)
	{
		s_h.fwd_heading = (float)IMU.GetAngularOrientationForAxis(2);
	}
	s_h.fwd_known = true;
	s_h.fwd = fwd;
	NeuroG1FTrackFrontTarget(snap, left_det, right_det);

	bool new_front = false;
	for (int slot = 0; slot < 3; slot++)
	{
		const ToFReading_t &r = *slot_reading[slot];
		const uint32_t tick = snap.sample_tick[slot];
		s_h.stale[slot] = r.stale;

		// Preserve prior valid history while stale; only advance buffer on fresh non-stale samples.
		if (!r.stale && (!s_h.have_sample[slot] || tick != s_h.tick_curr[slot]))
		{
			const bool valid = (r.sig > slot_thresh[slot]) && (r.raw < kFarMmU16);
			const float prox = valid ? HyperbolicProx(r.raw) : 0.0f;
			const float sig_m = valid ? CalibratedSigMargin(r.sig, slot_thresh[slot]) : 0.0f;

			float vel = 0.0f;
			if (s_h.have_sample[slot] && s_h.valid_curr[slot] && valid)
			{
				const int32_t dt_ms = (int32_t)(tick - s_h.tick_curr[slot]);
				if (dt_ms > 0 && dt_ms <= kMaxVelDtMs)
				{
					vel = Clip1(((prox - s_h.prox_curr[slot]) / ((float)dt_ms * 0.001f)) * kVelScale);
				}
			}

			s_h.prox_prev[slot] = s_h.prox_curr[slot];
			s_h.valid_prev[slot] = s_h.valid_curr[slot];
			s_h.tick_prev[slot] = s_h.tick_curr[slot];

			s_h.prox_curr[slot] = prox;
			s_h.valid_curr[slot] = valid;
			s_h.tick_curr[slot] = tick;
			s_h.have_sample[slot] = true;
			s_h.sig_margin[slot] = sig_m;
			s_h.vel[slot] = vel;

			if (slot < 2)
			{
				new_front = true;
			}
		}
	}

	if (new_front && (left_det || right_det))
	{
		s_h.det_valid = true;
		s_h.det_tick = xTaskGetTickCount();
		if (left_det && right_det)
		{
			// Exact mirror-antisymmetric neutral tie-breaking.
			const int diff = (int)snap.distances.left.filtered - (int)snap.distances.right.filtered;
			if (diff < -1)
				s_h.det_side = 1.0f;
			else if (diff > 1)
				s_h.det_side = -1.0f;
			else
				s_h.det_side = 0.0f;
		}
		else
		{
			s_h.det_side = left_det ? 1.0f : -1.0f;
		}
		s_h.det_heading = (float)IMU.GetAngularOrientationForAxis(2);
	}
}

void NeuroG1FMatchStarted(void)
{
	s_h.started = true;
	s_h.start_tick = xTaskGetTickCount();
	s_h.det_valid = false;
	s_h.line_valid = false;
	s_h.coll_valid = false;
	s_h.coll_peak_latched = false;
	s_h.coll_peak_ay = 0.0f;
	s_h.fwd_known = false;
	s_h.fwd = false;
	s_h.have_step_tick = false;
	s_h.start_dir = lastDetOnLeft ? 1.0f : -1.0f;
	NeuroG1FResetFlagGuard();
	NeuroG1FResetRecState();
}

void NeuroG1FLineSeen(bool left, bool right)
{
	s_h.line_valid = true;
	s_h.line_tick = xTaskGetTickCount();
	s_h.line_side = (left && right) ? 0.0f : (left ? 1.0f : -1.0f);
	s_h.line_heading = (float)IMU.GetAngularOrientationForAxis(2);
	NeuroG1FResetFlagGuard();   // the edge escape comes first; no side spin after it
}

void NeuroG1FSampleCollisionPeak(void)
{
	if (!IMU.IsCollisionDetected())
	{
		return;
	}
	float ax_r = 0.0f;
	float ay_r = 0.0f;
	NeuroG1FReadRobotAccel(ax_r, ay_r);
	if (!s_h.coll_peak_latched || fabsf(ay_r) > fabsf(s_h.coll_peak_ay))
	{
		s_h.coll_peak_ay = ay_r;
		s_h.coll_peak_latched = true;
	}
}

void NeuroG1FCollisionSeen(bool front_det)
{
	float ax_r = 0.0f;
	float ay_r = 0.0f;
	NeuroG1FReadRobotAccel(ax_r, ay_r);
	if (s_h.coll_peak_latched && fabsf(s_h.coll_peak_ay) >= fabsf(ay_r))
	{
		ay_r = s_h.coll_peak_ay;
	}
	s_h.coll_peak_latched = false;
	s_h.coll_peak_ay = 0.0f;
	s_h.coll_valid = true;
	s_h.coll_tick = xTaskGetTickCount();
	s_h.coll_was_blind = !front_det;
	s_h.coll_side_latched = Clip1(ay_r);
}

void NeuroG1FFeatures(float in[kNeuroG1FBaseInputs])
{
	const TickType_t now = xTaskGetTickCount();

	// Paired front ToF features: hyperbolic proximity, valid-gated velocity, calibrated signal margin.
	in[NN_G1F_IN_FL_PROX] = s_h.stale[0] ? 0.0f : s_h.prox_curr[0];
	in[NN_G1F_IN_FR_PROX] = s_h.stale[1] ? 0.0f : s_h.prox_curr[1];
	in[NN_G1F_IN_FL_VEL]  = s_h.stale[0] ? 0.0f : s_h.vel[0];
	in[NN_G1F_IN_FR_VEL]  = s_h.stale[1] ? 0.0f : s_h.vel[1];
	in[NN_G1F_IN_FL_SIG]  = s_h.stale[0] ? 0.0f : s_h.sig_margin[0];
	in[NN_G1F_IN_FR_SIG]  = s_h.stale[1] ? 0.0f : s_h.sig_margin[1];

	in[NN_G1F_IN_PREV_LEFT]  = s_h.cmd_left;
	in[NN_G1F_IN_PREV_RIGHT] = s_h.cmd_right;

	// Rear ToF (even scalars)
	const bool use_rear = NeuroG1FParams.net_use_rear >= 0.5;
	in[NN_G1F_IN_RR_PROX] = (use_rear && !s_h.stale[2]) ? s_h.prox_curr[2] : 0.0f;
	in[NN_G1F_IN_RR_VEL]  = (use_rear && !s_h.stale[2]) ? s_h.vel[2] : 0.0f;
	in[NN_G1F_IN_RR_SIG]  = (use_rear && !s_h.stale[2]) ? s_h.sig_margin[2] : 0.0f;

	const float heading = (float)IMU.GetAngularOrientationForAxis(2);
	if (s_h.det_valid)
	{
		const float dt = (float)(now - s_h.det_tick);
		in[NN_G1F_IN_SINCE_DET]      = Clamp01(dt / 2000.0f);
		in[NN_G1F_IN_SINCE_DET_LONG] = Clamp01(dt / 10000.0f);
		in[NN_G1F_IN_DET_SIDE]       = s_h.det_side;
		in[NN_G1F_IN_TURNED]         = HeadingPID::WrapAngleDeg180(heading - s_h.det_heading) / 180.0f;
	}
	else
	{
		in[NN_G1F_IN_SINCE_DET]      = 1.0f;
		in[NN_G1F_IN_SINCE_DET_LONG] = 1.0f;
		in[NN_G1F_IN_DET_SIDE]       = 0.0f;
		in[NN_G1F_IN_TURNED]         = 0.0f;
	}

	if (s_h.line_valid)
	{
		const float dt = (float)(now - s_h.line_tick);
		in[NN_G1F_IN_SINCE_LINE]  = Clamp01(dt / 2000.0f);
		in[NN_G1F_IN_LINE_SIDE]   = s_h.line_side;
		in[NN_G1F_IN_LINE_TURNED] = HeadingPID::WrapAngleDeg180(heading - s_h.line_heading) / 180.0f;
	}
	else
	{
		in[NN_G1F_IN_SINCE_LINE]  = 1.0f;
		in[NN_G1F_IN_LINE_SIDE]   = 0.0f;
		in[NN_G1F_IN_LINE_TURNED] = 0.0f;
	}

	if (s_h.started)
	{
		in[NN_G1F_IN_SINCE_START] = Clamp01((float)(now - s_h.start_tick) / 3000.0f);
	}
	else
	{
		in[NN_G1F_IN_SINCE_START] = 0.0f;
	}

	in[NN_G1F_IN_ATTACK_ERR] = s_h.fwd ? (HeadingPID::WrapAngleDeg180(s_h.fwd_heading - heading) / 180.0f) : 0.0f;
	in[NN_G1F_IN_START_DIR]  = s_h.start_dir;
	in[NN_G1F_IN_GYRO_Z]     = Clip1((float)IMU.GetAngularRateForAxis(2) / 720.0f);

	float ax_r = 0.0f;
	float ay_r = 0.0f;
	NeuroG1FReadRobotAccel(ax_r, ay_r);
	in[NN_G1F_IN_ACCEL_FWD] = Clip1(ax_r / 2.0f);
	in[NN_G1F_IN_ACCEL_LAT] = Clip1(ay_r / 2.0f);

	if (s_h.coll_valid)
	{
		const float dt = (float)(now - s_h.coll_tick);
		const float since_coll = Clamp01(dt / 1000.0f);
		in[NN_G1F_IN_SINCE_COLL] = since_coll;
		const float blind_decay = Clamp01(1.0f - dt / 500.0f);
		in[NN_G1F_IN_COLL_BLIND] = s_h.coll_was_blind ? blind_decay : 0.0f;
		in[NN_G1F_IN_COLL_SIDE]  = s_h.coll_side_latched * (1.0f - since_coll);
	}
	else
	{
		in[NN_G1F_IN_SINCE_COLL] = 1.0f;
		in[NN_G1F_IN_COLL_BLIND] = 0.0f;
		in[NN_G1F_IN_COLL_SIDE]  = 0.0f;
	}
}

float NeuroG1FConsumeStepDtMs(void)
{
	const TickType_t now = xTaskGetTickCount();
	float dt_ms = 0.0f;
	if (s_h.have_step_tick)
	{
		const int32_t diff = (int32_t)(now - s_h.last_step_tick);
		dt_ms = (diff > 0) ? (float)diff : 0.0f;
	}
	s_h.have_step_tick = true;
	s_h.last_step_tick = now;
	return dt_ms;
}

void NeuroG1FStep(Robot *obj)
{
	float in[kNeuroG1FBaseInputs];
	float out[kNeuroG1FOutputs];
	NeuroG1FFeatures(in);
	const float dt_ms = NeuroG1FConsumeStepDtMs();
	const bool use_rec = NeuroG1FParams.net_use_rec >= 0.5;
	NeuroG1FForward(in, dt_ms, use_rec, out);
	NeuroG1FFlagGuard(out);
	NeuroG1FSetMotors(out[0], out[1]);
	if (s_h.det_valid)
	{
		if (s_h.det_side > 0.0f)
			lastDetOnLeft = true;
		else if (s_h.det_side < 0.0f)
			lastDetOnLeft = false;
	}
	obj->SetFlashPeriodMS(100);

	const uint32_t now = HAL_GetTick();
	if ((now - s_h.nn_trace_tick) >= 100)
	{
		s_h.nn_trace_tick = now;
		char message[64];
		sprintf(message, "NN: L=%.2f R=%.2f", out[0], out[1]);
		logger.Log(message, LOGLEVEL_TRACE);
	}
}

// Weak simulator hook (defined in ParamsApi_MiniNeuroG1F.cpp; NULL on STM32).
extern "C" void MiniNeuroG1F_RecordSample(const float *in, int count, float left, float right) __attribute__((weak));

void NeuroG1FRecordTeacher(const float in[kNeuroG1FBaseInputs], bool use_shadow_label)
{
	if (MiniNeuroG1F_RecordSample)
	{
		const float l = use_shadow_label ? s_h.teacher_cmd_left : s_h.cmd_left;
		const float r = use_shadow_label ? s_h.teacher_cmd_right : s_h.cmd_right;
		MiniNeuroG1F_RecordSample(in, NEUROG1F_INPUTS, l, r);
	}
}

#endif
