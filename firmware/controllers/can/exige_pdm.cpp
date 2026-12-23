/**
 * @file exige_pdm.cpp
 *
 * Fuel pump: the pressure loop is the one of rusEFI ("PWM pressure control" fuel pump mode). No
 * board output is assigned to the pump, its duty goes to the PDM which drives the pump.
 *
 * Fans and water pump: duty against coolant temperature, from the script curves named FanDuty,
 * Fan2Duty and WaterPumpDuty. A missing curve means "no command": the PDM keeps its own fallback
 * for that output. Coolant temperature lost: full cooling.
 *
 * Start allowed: clutch pressed and engine not running yet. While the ECU talks, the PDM does not
 * run the starter without it.
 *
 * After-run: key off (PDM state 0) and hot coolant, the ECU asks the PDM to keep the water pump and
 * the fans for a bounded time.
 */

#include "pch.h"

#if EFI_CAN_SUPPORT || EFI_UNIT_TEST

#include "exige_pdm.h"
#include "can_msg_tx.h"
#include "script_impl.h"
#include "fuel_pump.h"

static constexpr uint8_t NO_COMMAND = 255;

// Above this speed the engine runs by itself: no more starter
static constexpr float START_MAX_RPM = 450;

static constexpr float AFTER_RUN_ON_C = 95;
static constexpr float AFTER_RUN_OFF_C = 88;
static constexpr uint32_t FRAMES_PER_SECOND = 50;
static constexpr uint32_t AFTER_RUN_MAX_FRAMES = 300 * FRAMES_PER_SECOND;
// The frame carries the remaining time in 4 s steps
static constexpr uint32_t AFTER_RUN_FRAMES_PER_STEP = 4 * FRAMES_PER_SECOND;

// 0.5 % per bit
static uint8_t encodePercent(float value) {
	return static_cast<uint8_t>(clampF(0, value, 100) * 2 + 0.5f);
}

static uint8_t getCoolingCommand(const char* curveName) {
	auto curve = getCurveIndexByName(curveName);
	if (!curve) {
		return NO_COMMAND;
	}
	auto clt = Sensor::get(SensorType::Clt);
	return encodePercent(clt ? getCurveValue(curve.Value, clt.Value) : 100);
}

uint8_t ExigePdmCommand::getAfterRunRemaining(float rpm) {
	if (!m_isKeyOff || rpm > 0) {
		m_isAfterRunDecided = false;
		m_afterRunFramesLeft = 0;
		return 0;
	}

	auto clt = Sensor::get(SensorType::Clt);
	if (!m_isAfterRunDecided) {
		// The key was just switched off. Temperature lost: cool down anyway.
		m_isAfterRunDecided = true;
		m_afterRunFramesLeft = (!clt || clt.Value > AFTER_RUN_ON_C) ? AFTER_RUN_MAX_FRAMES : 0;
	} else if (clt && clt.Value < AFTER_RUN_OFF_C) {
		m_afterRunFramesLeft = 0;
	}

	auto remaining = (m_afterRunFramesLeft + AFTER_RUN_FRAMES_PER_STEP - 1) / AFTER_RUN_FRAMES_PER_STEP;
	if (m_afterRunFramesLeft > 0) {
		m_afterRunFramesLeft--;
	}
	return remaining;
}

void ExigePdmCommand::build(uint8_t (&data)[8]) {
	auto& pump = engine->module<FuelPumpController>().unmock();
	bool isPumpRequested = pump.isFuelPumpOn;
	float rpm = Sensor::getOrZero(SensorType::Rpm);
	bool isStartAllowed = rpm < START_MAX_RPM && engine->engineState.clutchDownState;

	data[0] = encodePercent(isPumpRequested ? (float)pump.fuelPumpDuty : 0);
	data[1] = getCoolingCommand("FanDuty");
	data[2] = getCoolingCommand("Fan2Duty");
	data[3] = getCoolingCommand("WaterPumpDuty");
	data[4] = (rpm > 0 ? 1 : 0) | (isPumpRequested ? 2 : 0) | (isStartAllowed ? 4 : 0);
	data[5] = getAfterRunRemaining(rpm);
	data[6] = 0;
	data[7] = ++m_counter;
}

void ExigePdmCommand::onStatus(const uint8_t (&data)[8]) {
	uint8_t counter = data[7];
	if (m_hasStatus && counter == m_lastStatusCounter) {
		// Counter stuck: the PDM is frozen, its state means nothing
		return;
	}
	m_hasStatus = true;
	m_lastStatusCounter = counter;
	// PdmState, bits 4-5 of byte 1: 0 key off, 1 waiting for the ECU, 2 normal, 3 fallback
	m_isKeyOff = ((data[1] >> 4) & 3) == 0;
}

static ExigePdmCommand command;

void sendExigePdmCommand() {
	uint8_t data[8];
	command.build(data);

	CanTxMessage msg(CanCategory::NBC, EXIGE_PDM_COMMAND_ID, 8, /*bus*/0, /*isExtended*/false);
	for (size_t i = 0; i < 8; i++) {
		msg[i] = data[i];
	}
}

void processExigePdmStatus(size_t busIndex, const CANRxFrame& frame) {
	if (busIndex == 0 && !CAN_ISX(frame) && CAN_ID(frame) == EXIGE_PDM_STATUS_ID && frame.DLC == 8) {
		uint8_t data[8];
		memcpy(data, frame.data8, sizeof(data));
		command.onStatus(data);
	}
}

#endif // EFI_CAN_SUPPORT || EFI_UNIT_TEST
