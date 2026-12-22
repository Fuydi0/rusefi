/**
 * @file exige_pdm.h
 *
 * Exige project: command frame sent by the ECU to the home-made power distribution module (PDM).
 *
 *   PdmStatus 0x502 (PDM, 10 Hz) --> key off? --+
 *   coolant, rpm, clutch, fuel pump controller -+--> EcuToPdm 0x100 (50 Hz) --> PDM
 *
 * This frame is also the sign of life of the ECU: 100 ms without it and the PDM applies its own
 * fallback states. It is built here and not in the Lua script so that a script error, or a script
 * reload from the tuning software, cannot stop it. Layout: exige/can/exige.dbc.
 */

#pragma once

#include "can.h"

static constexpr uint32_t EXIGE_PDM_COMMAND_ID = 0x100;
static constexpr uint32_t EXIGE_PDM_STATUS_ID = 0x502;

class ExigePdmCommand {
public:
	// Fills the 8 bytes of the next frame. Called at 50 Hz: the after-run countdown relies on it.
	void build(uint8_t (&data)[8]);

	// PdmStatus frame received
	void onStatus(const uint8_t (&data)[8]);

private:
	uint8_t getAfterRunRemaining(float rpm);

	uint8_t m_counter = 0;

	// Written by the CAN RX thread, read by the CAN TX thread: single bytes
	volatile bool m_isKeyOff = false;
	bool m_hasStatus = false;
	uint8_t m_lastStatusCounter = 0;

	bool m_isAfterRunDecided = false;
	uint32_t m_afterRunFramesLeft = 0;
};

void sendExigePdmCommand();
void processExigePdmStatus(size_t busIndex, const CANRxFrame& frame);
