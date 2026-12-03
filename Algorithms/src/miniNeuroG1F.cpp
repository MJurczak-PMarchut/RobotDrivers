/*
 * miniNeuroG1F.cpp
 *
 * miniNeuroG1F: miniNeuroG1 for opponents with decoy flags, chosen before the match (strategy
 * "NEUROG1F"). A copy of miniNeuroG1 (Gemini Generation-1 neural strategy, Z2-equivariant
 * CT-RNN, 27+4r->16[8p]->2, 273 weights, the same network layout, so G1 weights are its start)
 * plus the anti-flag guard of the NEURAL policy (NeuroG1FFlagGuard(), MiniNeuroG1FHelpers.cpp;
 * off by default, then G1F plays bit for bit like G1):
 *  - policy_mode 0: upgraded teacher FSM (bit-exact to V1 when rear_turn_enable=0,
 *    coll_turn_enable=0, oob_mode=0, plus forward_det reset on FIGHT entry); records
 *    (features, u_teacher) in the simulator;
 *  - policy_mode 1: neural policy (NEURAL state) with CT-RNN recurrence, NEURAL IMU
 *    collision detection/clearing, and adaptive oob_mode (0/1/2);
 *  - policy_mode 2: shadow-teacher DAgger stepping teacher FSM for labels while driving
 *    dagger_beta * u_teacher + (1 - dagger_beta) * u_student.
 */
#include "cmsis_os2.h"
#include "osapi.h"
#include "portmacro.h"
#include "stm32h7xx_hal.h"
#include <cmath>
#include <stdio.h>
#include <string.h>
#if defined(ROBOT_MINI_NEURO_G1F) || defined(ROBOT_ALGO_SELECT)
#include "Algo.hpp"
#include "HeadingPID.hpp"
#include "vl53l1x.hpp"
#include "L9960T.hpp"
#include "DirtyLogger.hpp"
#include <string>
#include "lsm6dso.hpp"
#include "Adafruit_SSD1327.h"
#include "osapi_mortal_thread.h"
#include "semphr.h"
#include "MiniNeuroG1FHelpers.hpp"
using namespace neuro_g1f;

#define G1F_INIT_TIMEOUT_MS 6000
#define G1F_SEARCH_STRATEGY_CHANGE_TIME ((TickType_t)NeuroG1FParams.search_strategy_change_ms)
#define G1F_LOOP_WAKE_TIMEOUT_MS 10
#define G1F_ROBOT_RUN_PRIORITY (tskIDLE_PRIORITY + 2)

#define G1F_OOB_STOP_MS ((uint32_t)NeuroG1FParams.oob_stop_ms)
#define G1F_OOB_BACK_MS ((uint32_t)NeuroG1FParams.oob_back_ms)
#define G1F_OOB_TURN_MS ((uint32_t)NeuroG1FParams.oob_turn_ms)
enum { G1F_OOB_STOP = MANOEUVRE_IDLE + 1, G1F_OOB_BACK, G1F_OOB_TURN };

#define G1F_LED2_ON  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET)
#define G1F_LED2_OFF HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET)

volatile bool neuro_g1f::lastDetOnLeft = false;

void NeuroG1FResetStaticState(void)
{
	neuro_g1f::lastDetOnLeft = false;
	NeuroG1FResetHelpersState();
	NeuroG1FResetRecState();
	MiniNeuroG1F_ResetParams();
}

bool MiniNeuroG1F::OobTurnLeft(void) const
{
	if (NeuroG1FParams.oob_turn_mode >= 0.5 && (LineDetOnLeft() != LineDetOnRight()))
	{
		return LineDetOnRight();
	}
	return lastDetOnLeft;
}

void MiniNeuroG1F::begin(void)
{
	for (auto &threshold : SigPerSPADThreshold)
	{
		threshold = 2000;
	}
	heading_pid.SetGains((float)NeuroG1FParams.pid_kp, (float)NeuroG1FParams.pid_ki, (float)NeuroG1FParams.pid_kd);
	NeuroG1FInitImuTransform();
	was_running = true;
	flash_period_ms = 100;
	logger.Init();
	logger.StartTimestamp();
	logger.Log("--- INIT Started ---", LOGLEVEL_INFO);

	HAL_GPIO_WritePin(EXT_LDO_EN_GPIO_Port, EXT_LDO_EN_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(NCS1_GPIO_Port, NCS1_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(NCS2_GPIO_Port, NCS2_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

	HAL_Delay(kExtLdoOffMs);
	HAL_GPIO_WritePin(EXT_LDO_EN_GPIO_Port, EXT_LDO_EN_Pin, GPIO_PIN_SET);
	HAL_Delay(250);
#ifdef DEBUG_SCREEN
	logger.Log("--- Display Started ---", LOGLEVEL_INFO);

	_init_display();
	display.println("MiniSumo Init Started");
	_init_pg_draw_boundry();
	_init_pg_draw_percentage(10);
	display.setCursor(0, 20);
	_init_log_print_message("---------------------");
	_init_log_print_message("SD Initialized");
	DisplayThread.RequestUpdate();
#endif
	IMU.Init();
	HAL_Delay(100);
	IMU.StartCalibrationOrientation();
#ifdef DEBUG_SCREEN
	_init_pg_draw_percentage(20);
	_init_log_print_message("IMU Initialized");
	DisplayThread.RequestUpdate();
#endif
	HAL_Delay(250);
#ifdef DEBUG_SCREEN
	_init_pg_draw_percentage(45);
#endif
	IMU.CalibrateOrientation();
#ifdef DEBUG_SCREEN
	_init_log_print_message("IMU Calibration");
	DisplayThread.RequestUpdate();
#endif
	HAL_Delay(200);
#ifdef DEBUG_SCREEN
	_init_log_print_message("Start ToF task");
	_init_pg_draw_percentage(75);
	DisplayThread.RequestUpdate();
#endif
	ToF_Sensor::StartSensorTask();
	logger.Log("--- Sensor Task Started---", LOGLEVEL_INFO);
	HAL_GPIO_WritePin(MD_NDIS_GPIO_Port, MD_NDIS_Pin, GPIO_PIN_SET);
	MOTOR_CONTROLLERS[MOTOR_LEFT].Disable();
	MOTOR_CONTROLLERS[MOTOR_RIGHT].Disable();
	MOTOR_CONTROLLERS[MOTOR_LEFT].Init(0);
	logger.Log("--- Motors Started ---", LOGLEVEL_INFO);

	while (MOTOR_CONTROLLERS[MOTOR_LEFT].CheckIfControllerInitializedOk() != HAL_OK)
	{
		taskYIELD();
	}

	MOTOR_CONTROLLERS[MOTOR_RIGHT].Init(0);
	flash_period_ms = 300;
	while (MOTOR_CONTROLLERS[MOTOR_RIGHT].CheckIfControllerInitializedOk() != HAL_OK)
	{
		taskYIELD();
	}
	MCInterface::run();

	flash_period_ms = 2000;
	while (ToF_Sensor::CheckInitializationCplt() != true)
	{
		taskYIELD();
	}
#ifdef DEBUG_SCREEN
	_init_log_print_message("ToF OK");
	_init_pg_draw_percentage(100);
#endif

	logger.Log("--- INIT Completed ---", LOGLEVEL_INFO);

	MOTOR_CONTROLLERS[MOTOR_LEFT].Disable();
	MOTOR_CONTROLLERS[MOTOR_RIGHT].Disable();
#ifdef DEBUG_SCREEN
	_init_log_print_message("INIT COMPLETED");
	_init_log_print_message("---------------------");
	DisplayThread.RequestUpdate();
	vTaskDelay(10);

	StatsBox[0].attach_stat("L");
	StatsBox[0].attach_stat("P");
	StatsBox[0].attach_stat("T");
#endif
	this->setPriority(G1F_ROBOT_RUN_PRIORITY);
}

void MiniNeuroG1F::loop(void)
{
	const TickType_t wait_ticks = run_again_ ? 0 :
		manoeuvre_.WaitTicks(pdMS_TO_TICKS(G1F_LOOP_WAKE_TIMEOUT_MS));
	EventBits_t events = 0;
	EventGroupHandle_t tof_events = ToF_Sensor::GetEventHandle();
	if (tof_events != NULL)
	{
		events = xEventGroupWaitBits(tof_events, TOF_EVENT_MASK | G1F_LINE_EVENT_BIT,
		                             pdTRUE, pdFALSE, wait_ticks);
	}
	else
	{
		vTaskDelay(pdMS_TO_TICKS(G1F_LOOP_WAKE_TIMEOUT_MS));
	}

	const TickType_t now = xTaskGetTickCount();
	const bool new_tof_data = ((events & G1F_TOF_FRONT_MASK) != 0) ||
		((now - last_eval_tick_) >= pdMS_TO_TICKS(G1F_TOF_EVAL_TIMEOUT_MS));

	// Single consistent ToF snapshot per loop pass (removes double read & tick TOCTOU).
	const SensorDistancesG1F_t snap = GetValidatedDistancesG1F();
	if (new_tof_data)
	{
		last_eval_tick_ = now;
		opponent_detected_ = isOpponentDetectedG1F(snap);
	}
	NeuroG1FUpdateMemory(snap);

	const int policy_mode = (int)NeuroG1FParams.policy_mode;
	const bool use_net = (policy_mode == 1);
	const bool shadow_dagger = (policy_mode == 2);
	const int oob_mode = (int)NeuroG1FParams.oob_mode;

	const State_t state_before_start_check = eFSM_state_;
	eFSM_state_ = CheckStartCondition(eFSM_state_);
	if (state_before_start_check == WAIT_FOR_START && eFSM_state_ == FIGHT)
	{
		NeuroG1FMatchStarted();
		oob_grace_active_ = false;
		rear_spin_active_ = false;
	}

	// policy_mode 1: NEURAL replaces FIGHT, LOOK_FOR_OPPONENT_1, LOOK_FOR_OPPONENT_2.
	if (use_net && (eFSM_state_ == FIGHT || eFSM_state_ == LOOK_FOR_OPPONENT_1 || eFSM_state_ == LOOK_FOR_OPPONENT_2))
	{
		eFSM_state_ = NEURAL;
	}

	// Edge check before any fighting/searching state sets the motors.
	if (eFSM_state_ == FIGHT || eFSM_state_ == LOOK_FOR_OPPONENT_1 || eFSM_state_ == NEURAL)
	{
		const bool out = isOutOfBounds();
		if (oob_mode == 2 && eFSM_state_ == NEURAL)
		{
			if (!out)
			{
				oob_grace_active_ = false;
			}
			else if (LineDetOnLeft() && LineDetOnRight())
			{
				// Dual-sensor hit: immediate hard OOB.
				oob_grace_active_ = false;
				eFSM_state_ = OUT_OF_BOUNDS;
			}
			else
			{
				// Single-sensor soft-pivot grace watchdog.
				if (!oob_grace_active_)
				{
					oob_grace_active_ = true;
					oob_grace_start_ = now;
				}
				if ((now - oob_grace_start_) >= pdMS_TO_TICKS((uint32_t)NeuroG1FParams.oob_grace_ms))
				{
					oob_grace_active_ = false;
					eFSM_state_ = OUT_OF_BOUNDS;
				}
			}
		}
		else if (out)
		{
			oob_grace_active_ = false;
			eFSM_state_ = OUT_OF_BOUNDS;
		}
	}

	// IMU collision handling across BOTH teacher FSM states AND NEURAL mode.
	if (eFSM_state_ == NEURAL && IMU.IsCollisionDetected())
	{
		NeuroG1FCollisionSeen(opponent_detected_);
		IMU.ClearCollisionDetected();
		logger.Log("Collision in state NEURAL", LOGLEVEL_INFO);
	}
	else if ((eFSM_state_ == LOOK_FOR_OPPONENT_1 || eFSM_state_ == LOOK_FOR_OPPONENT_2) &&
	         !manoeuvre_.active && IMU.IsCollisionDetected())
	{
		NeuroG1FCollisionSeen(false);
		IMU.ClearCollisionDetected();
		char collision_message[100];
		sprintf(collision_message, "Collision in state %s", StateName(eFSM_state_));
		logger.Log(collision_message, LOGLEVEL_INFO);
		if (NeuroG1FParams.coll_turn_enable >= 0.5)
		{
			float ax_r = 0.0f;
			float ay_r = 0.0f;
			NeuroG1FReadRobotAccel(ax_r, ay_r);
			lastDetOnLeft = (ay_r >= 0.0f);
		}
		last_detection_tick_ = xTaskGetTickCount();
		eFSM_state_ = LOOK_FOR_OPPONENT_1;
	}
	else if (eFSM_state_ == FIGHT && IMU.IsCollisionDetected())
	{
		NeuroG1FCollisionSeen(true);
		logger.Log("----  Contact with opponent detected while fighting ----", LOGLEVEL_INFO);
		IMU.ClearCollisionDetected();
	}

	// Teacher feature capture (policy_mode 0) or shadow-teacher DAgger blending (policy_mode 2).
	float teacher_in[kNeuroG1FBaseInputs];
	const bool teacher = !use_net &&
		(eFSM_state_ == FIGHT || eFSM_state_ == LOOK_FOR_OPPONENT_1 || eFSM_state_ == LOOK_FOR_OPPONENT_2);
	if (teacher)
	{
		NeuroG1FFeatures(teacher_in);
		if (shadow_dagger)
		{
			float student_out[kNeuroG1FOutputs];
			const float dt_ms = NeuroG1FConsumeStepDtMs();
			const bool use_rec = NeuroG1FParams.net_use_rec >= 0.5;
			NeuroG1FForward(teacher_in, dt_ms, use_rec, student_out);
			NeuroG1FBeginShadowStep(student_out, (float)NeuroG1FParams.dagger_beta);
		}
	}

	const bool state_entry = (eFSM_state_ != stepped_state_);
	stepped_state_ = eFSM_state_;
	if (state_entry)
	{
		manoeuvre_.End();
		rear_spin_active_ = false;
		G1F_LED2_OFF;
		if (eFSM_state_ == FIGHT)
		{
			// Fix V1/V2 bug: reset forward_det on every FIGHT entry so symmetric re-entry latches heading.
			NeuroG1FResetFightState();
		}
	}

	switch (eFSM_state_)
	{
	case CALIBRATE:
	{
		Calibrate();
		eFSM_state_ = WAIT_FOR_START;
#ifdef DEBUG_SCREEN
		display.setCursor(0, 0);
		display.println("State: WAIT FOR START");
#endif
		IMU.ResetAngularOrientation();
	}
	break;
	case WAIT_FOR_START:
	{
		if (state_entry)
		{
			StrategySelectionReset();
		}
		StrategySelectionStep();
		last_detection_tick_ = xTaskGetTickCount();
		NeuroG1FSetMotors(0.0f, 0.0f);
		if (!direction_ack_)
		{
			if (IMU.GetAngularOrientationForAxis(2) > 60)
			{
				lastDetOnLeft = false;
				direction_ack_ = true;
			}
			else if (IMU.GetAngularOrientationForAxis(2) < -60)
			{
				lastDetOnLeft = true;
				direction_ack_ = true;
			}
		}
		else
		{
			IMU.ResetAngularOrientation();
		}
		IMU.ClearCollisionDetected();
	}
	break;
	case FIGHT:
	{
		direction_ack_ = true;
		if (new_tof_data && !opponent_detected_)
		{
			eFSM_state_ = LOOK_FOR_OPPONENT_1;
			last_detection_tick_ = xTaskGetTickCount();
		}
		else
		{
			FightAlgorithm(snap);
		}
		if (isOutOfBounds())
		{
			eFSM_state_ = OUT_OF_BOUNDS;
		}
	}
	break;
	case OUT_OF_BOUNDS:
	{
		if (state_entry || !manoeuvre_.active)
		{
			G1F_LED2_ON;
			NeuroG1FSetMotors(0.0f, 0.0f);
			manoeuvre_.EnterPhase(G1F_OOB_STOP, G1F_OOB_STOP_MS);
			char oob_message[100];
			sprintf(oob_message, " Out Of Bounds: line %s%s, escape turn %s",
			        LineDetOnLeft() ? "L" : "", LineDetOnRight() ? "R" : "",
			        OobTurnLeft() ? "LEFT" : "RIGHT");
			logger.Log(oob_message, LOGLEVEL_INFO);
		}
		else
		{
			// oob_mode >= 1: opponent-aware early exit in OOB_TURN and rear-obstacle shortening in OOB_BACK.
			const bool on_line_now = (oob_mode >= 1) ? isOutOfBounds() : false;
			const bool rear_close = (oob_mode >= 1) && !snap.distances.rear.stale &&
				(snap.distances.rear.filtered < NeuroG1FParams.oob_rear_stop_mm);
			const bool back_min_done = (oob_mode >= 1) && (manoeuvre_.phase == G1F_OOB_BACK) &&
				((now - oob_back_start_) >= pdMS_TO_TICKS((uint32_t)NeuroG1FParams.oob_back_min_ms));

			if (oob_mode >= 1 && manoeuvre_.phase == G1F_OOB_TURN && !on_line_now && opponent_detected_)
			{
				manoeuvre_.End();
				eFSM_state_ = use_net ? NEURAL : FIGHT;
			}
			else if (manoeuvre_.PhaseDone() ||
			         (oob_mode >= 1 && manoeuvre_.phase == G1F_OOB_BACK && back_min_done && !on_line_now && rear_close))
			{
				switch (manoeuvre_.phase)
				{
				case G1F_OOB_STOP:
					NeuroG1FSetMotors((float)(-NeuroG1FParams.oob_back_speed), (float)(-NeuroG1FParams.oob_back_speed));
					oob_back_start_ = now;
					manoeuvre_.EnterPhase(G1F_OOB_BACK, G1F_OOB_BACK_MS);
					break;
				case G1F_OOB_BACK:
					if (OobTurnLeft())
						NeuroG1FSetMotors((float)(-NeuroG1FParams.oob_turn_speed), (float)NeuroG1FParams.oob_turn_speed);
					else
						NeuroG1FSetMotors((float)NeuroG1FParams.oob_turn_speed, (float)(-NeuroG1FParams.oob_turn_speed));
					manoeuvre_.EnterPhase(G1F_OOB_TURN, G1F_OOB_TURN_MS);
					break;
				default:
					manoeuvre_.End();
					if (use_net)
					{
						// Direct NEURAL return (eliminates spurious OOB -> FIGHT/LOOK_1 -> NEURAL bounce).
						eFSM_state_ = NEURAL;
					}
					else if (opponent_detected_)
					{
						eFSM_state_ = FIGHT;
					}
					else
					{
						eFSM_state_ = LOOK_FOR_OPPONENT_1;
						last_detection_tick_ = xTaskGetTickCount();
					}
					break;
				}
			}
		}
	}
	break;
	case LOOK_FOR_OPPONENT_1:
	{
		const double SteeringTrim = (!lastDetOnLeft) ? NeuroG1FParams.search_spin_speed : -NeuroG1FParams.search_spin_speed;
		if (opponent_detected_)
		{
			rear_spin_active_ = false;
			eFSM_state_ = FIGHT;
			NeuroG1FSetMotors((float)(-SteeringTrim), (float)SteeringTrim);
			if (!shadow_dagger)
			{
				vTaskDelay(10);
			}
		}
		else
		{
			this->SetFlashPeriodMS(1000);

			// Opt-in teacher upgrade: fast 180-deg spin when rear ToF spots opponent behind us.
			if (NeuroG1FParams.rear_turn_enable >= 0.5)
			{
				const bool rear_det = !snap.distances.rear.stale &&
					(snap.distances.rear.filtered < NeuroG1FParams.rear_dist_mm);
				if (!rear_spin_active_ && rear_det)
				{
					rear_spin_active_ = true;
					rear_spin_start_heading_ = (float)IMU.GetAngularOrientationForAxis(2);
					rear_spin_start_tick_ = now;
				}
			}

			if (rear_spin_active_)
			{
				const float turned = fabsf(HeadingPID::WrapAngleDeg180(
					(float)IMU.GetAngularOrientationForAxis(2) - rear_spin_start_heading_));
				const bool timed_out = (now - rear_spin_start_tick_) >= pdMS_TO_TICKS(G1F_ROTATION_TIMEOUT);
				if (turned >= 165.0f || timed_out)
				{
					rear_spin_active_ = false;
				}
				const float spin = (float)NeuroG1FParams.turn_outer_speed;
				if (lastDetOnLeft)
					NeuroG1FSetMotors(-spin, spin);
				else
					NeuroG1FSetMotors(spin, -spin);
				eFSM_state_ = LOOK_FOR_OPPONENT_1;
			}
			else
			{
				NeuroG1FSetMotors((float)SteeringTrim, (float)(-SteeringTrim));
				if ((xTaskGetTickCount() - last_detection_tick_) < G1F_SEARCH_STRATEGY_CHANGE_TIME)
				{
					eFSM_state_ = LOOK_FOR_OPPONENT_1;
				}
				else
				{
					eFSM_state_ = LOOK_FOR_OPPONENT_2;
				}
			}
		}
		eFSM_state_ = isOutOfBounds() ? OUT_OF_BOUNDS : eFSM_state_;
	}
	break;
	case LOOK_FOR_OPPONENT_2:
	{
		if (NeuroG1FParams.rear_turn_enable >= 0.5 && !opponent_detected_ && !manoeuvre_.active &&
		    !snap.distances.rear.stale && (snap.distances.rear.filtered < NeuroG1FParams.rear_dist_mm))
		{
			last_detection_tick_ = now;
			eFSM_state_ = LOOK_FOR_OPPONENT_1;
		}
		else
		{
			eFSM_state_ = neuro_g1f::LookForOpponent2(this, &manoeuvre_, opponent_detected_);
		}
	}
	break;
	case NEURAL:
	{
		direction_ack_ = true;
		NeuroG1FStep(this);
	}
	break;
	case NOP:
		break;
	default:
		eFSM_state_ = WAIT_FOR_START;
		break;
	}

	if (teacher)
	{
		if (shadow_dagger)
		{
			NeuroG1FEndShadowStep();
		}
		NeuroG1FRecordTeacher(teacher_in, shadow_dagger);
	}

	run_again_ = (eFSM_state_ != stepped_state_);
	if (run_again_)
	{
		stepped_state_ = NOP;
	}

	if (last_logged_state_ != eFSM_state_)
	{
		char state_message[100];
		sprintf(state_message, "FSM: %s -> %s", StateName(last_logged_state_), StateName(eFSM_state_));
		logger.Log(state_message, LOGLEVEL_INFO);
		last_logged_state_ = eFSM_state_;
	}
}

void MiniNeuroG1F::end(void)
{
}

void MiniNeuroG1F::PeriodicCheckCall(void)
{
	if (!periodic_init_)
	{
		periodic_start_tick_ = xTaskGetTickCount();
		flash_counter_ = flash_period_ms / 2;
		current_fc_ = flash_period_ms;
		periodic_init_ = true;
	}

	if (current_fc_ != flash_period_ms)
	{
		flash_counter_ = flash_period_ms / 2;
		current_fc_ = flash_period_ms;
	}
	if (!isInitCompleted())
	{
		if ((xTaskGetTickCount() - periodic_start_tick_) > G1F_INIT_TIMEOUT_MS)
		{
			if (!this->isRunning() && was_running)
			{
				this->run();
			}
			else
			{
				if (reset_counter_ >= 1)
				{
					logger.Flush();
					NVIC_SystemReset();
				}
				reset_counter_++;
				this->forceKill();
				ToF_Sensor::KillSensors();
				HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
				periodic_start_tick_ = xTaskGetTickCount();
			}
		}
	}
	if (call_count_ == 100)
	{
		if (diver_ == 5)
		{
			logger.Sync();
		}
#ifdef DEBUG_SCREEN
		DisplayThread.RequestUpdate();
#endif
		diver_ = (diver_ >= 5) ? 0 : (uint8_t)(diver_ + 1);
	}
	call_count_ = (call_count_ >= 100) ? 0 : (uint8_t)(call_count_ + 1);
	if (flash_counter_ == 0)
	{
		HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
	}
	flash_counter_ = (flash_counter_ == 0) ? (uint16_t)(flash_period_ms / 2) : (uint16_t)(flash_counter_ - 1);

	const bool line_now = LineSensors.Read() != 0;
	EventGroupHandle_t tof_events = ToF_Sensor::GetEventHandle();
	if (line_now && !line_prev_ && (tof_events != NULL))
	{
		xEventGroupSetBits(tof_events, G1F_LINE_EVENT_BIT);
	}
	line_prev_ = line_now;

	UpdateHeadingCorrection((float)IMU.GetAngularOrientationForAxis(2));
	NeuroG1FSampleCollisionPeak();
}

void MiniNeuroG1F::PeriodCB(void)
{
	MOTOR_CONTROLLERS[MOTOR_LEFT].SoftPWMCB_period();
	MOTOR_CONTROLLERS[MOTOR_RIGHT].SoftPWMCB_period();
}

Robot *CreateMiniNeuroG1F(void)
{
	return new MiniNeuroG1F();
}

#endif
