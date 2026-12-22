/*
 * Exige project: command frame sent by the ECU to the power distribution module (CAN 0x100),
 * against the message table of the project (exige/can/exige.dbc).
 */

#include "pch.h"
#include "exige_pdm.h"
#include "can_msg_tx.h"

namespace {

class ExigePdm : public testing::Test {
protected:
	void SetUp() override {
		Sensor::setMockValue(SensorType::Rpm, 3000);
		Sensor::setMockValue(SensorType::Clt, 95);
		pump().isFuelPumpOn = true;
		pump().fuelPumpDuty = 62.3f;

		// FanDuty: 0 % up to 90 C then 50 %; WaterPumpDuty: 30 % up to 60 C then 1 % per degree
		strcpy(config->scriptCurveName[2], "FanDuty");
		static const float fanBins[SCRIPT_CURVE_8] = { 20, 40, 60, 80, 90, 91, 110, 130 };
		static const float fanDuty[SCRIPT_CURVE_8] = { 0, 0, 0, 0, 0, 50, 50, 50 };
		copyArray(config->scriptCurve3Bins, fanBins);
		copyArray(config->scriptCurve3, fanDuty);
		strcpy(config->scriptCurveName[3], "WaterPumpDuty");
		setLinearCurve(config->scriptCurve4Bins, 60, 130, 1);
		setLinearCurve(config->scriptCurve4, 30, 100, 1);
	}

	FuelPumpController& pump() {
		return engine->module<FuelPumpController>().unmock();
	}

	void build() {
		dut.build(data);
	}

	void pdmStatus(uint8_t state) {
		uint8_t status[8] = { 0, static_cast<uint8_t>(state << 4), 0, 0, 0, 0, 0, ++m_statusCounter };
		dut.onStatus(status);
	}

	int afterRunSeconds() {
		build();
		return 4 * data[5];
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
	ExigePdmCommand dut;
	uint8_t data[8] = {};
	uint8_t m_statusCounter = 0;
};

CANTxFrame lastFrame;

msg_t keepFrame(CANDriver*, canmbx_t, CANTxFrame* frame, can_sysinterval_t) {
	lastFrame = *frame;
	return MSG_OK;
}

} // namespace

TEST_F(ExigePdm, SendsOnMainBusAndReadsPdmStatus) {
	CANDriver can;
	canTransmitMock = keepFrame;
	CanTxMessage::setDevice(0, &can);
	auto send = [] {
		lastFrame = {};
		sendExigePdmCommand();
		CanTxMessage::serviceOne(0);
	};

	send();
	EXPECT_EQ(CAN_ID(lastFrame), 0x100u);
	EXPECT_FALSE(CAN_ISX(lastFrame));
	EXPECT_EQ(lastFrame.DLC, 8);
	EXPECT_EQ(lastFrame.data8[1], 100);
	uint8_t firstCounter = lastFrame.data8[7];

	// Key off with hot coolant, on the main bus only
	Sensor::setMockValue(SensorType::Rpm, 0);
	Sensor::setMockValue(SensorType::Clt, 100);
	CANRxFrame status = {};
	status.SID = EXIGE_PDM_STATUS_ID;
	status.IDE = CAN_IDE_STD;
	status.DLC = 8;
	status.data8[7] = 1;
	processExigePdmStatus(1, status);
	send();
	EXPECT_EQ(lastFrame.data8[5], 0);
	processExigePdmStatus(0, status);
	send();
	EXPECT_EQ(lastFrame.data8[5], 75);
	EXPECT_EQ(lastFrame.data8[7], static_cast<uint8_t>(firstCounter + 2));

	CanTxMessage::removeDevice(0);
	canTransmitMock = nullptr;
}

TEST_F(ExigePdm, EncodesMessageTable) {
	build();
	EXPECT_EQ(data[0], 125);	// 62.3 % in 0.5 % steps
	EXPECT_EQ(data[1], 100);	// 50 %
	EXPECT_EQ(data[2], 255);	// no Fan2Duty curve: no command
	EXPECT_EQ(data[3], 130);	// 65 %
	EXPECT_EQ(data[4], 3);		// engine running, pump requested
	EXPECT_EQ(data[5], 0);
	EXPECT_EQ(data[6], 0);
	EXPECT_EQ(data[7], 1);

	build();
	EXPECT_EQ(data[7], 2) << "the counter moves on every frame";
}

TEST_F(ExigePdm, PumpOff) {
	pump().isFuelPumpOn = false;
	Sensor::setMockValue(SensorType::Rpm, 0);
	build();
	EXPECT_EQ(data[0], 0) << "the duty of the controller is ignored while the pump is off";
	EXPECT_EQ(data[4], 0);
}

TEST_F(ExigePdm, CoolantTemperatureLost) {
	Sensor::resetMockValue(SensorType::Clt);
	build();
	EXPECT_EQ(data[1], 200);
	EXPECT_EQ(data[2], 255);
	EXPECT_EQ(data[3], 200);
}

TEST_F(ExigePdm, StartAllowed) {
	auto isStartAllowed = [&](float rpm, bool isClutchDown) {
		Sensor::setMockValue(SensorType::Rpm, rpm);
		engine->engineState.clutchDownState = isClutchDown;
		build();
		return (data[4] & 4) != 0;
	};
	EXPECT_TRUE(isStartAllowed(0, true));
	EXPECT_TRUE(isStartAllowed(250, true)) << "still true while the starter turns the engine";
	EXPECT_FALSE(isStartAllowed(900, true));
	EXPECT_FALSE(isStartAllowed(0, false));
}

TEST_F(ExigePdm, AfterRun) {
	Sensor::setMockValue(SensorType::Rpm, 0);
	Sensor::setMockValue(SensorType::Clt, 100);
	EXPECT_EQ(afterRunSeconds(), 0) << "PDM never heard: the key position is unknown";
	pdmStatus(2);
	EXPECT_EQ(afterRunSeconds(), 0) << "key on";

	// Key off, hot coolant
	pdmStatus(0);
	EXPECT_EQ(afterRunSeconds(), 300);
	for (int i = 0; i < 50 * 100; i++) {
		build();
	}
	EXPECT_EQ(afterRunSeconds(), 200);

	// Between the two thresholds it goes on, below the lower one it ends for good
	Sensor::setMockValue(SensorType::Clt, 90);
	EXPECT_EQ(afterRunSeconds(), 200);
	Sensor::setMockValue(SensorType::Clt, 87);
	EXPECT_EQ(afterRunSeconds(), 0);
	Sensor::setMockValue(SensorType::Clt, 100);
	EXPECT_EQ(afterRunSeconds(), 0);

	// Next key cycle, temperature lost: cool down anyway, for a bounded time
	pdmStatus(2);
	build();
	pdmStatus(0);
	Sensor::resetMockValue(SensorType::Clt);
	EXPECT_EQ(afterRunSeconds(), 300);
	for (int i = 0; i < 50 * 300; i++) {
		build();
	}
	EXPECT_EQ(afterRunSeconds(), 0);
}

TEST_F(ExigePdm, AfterRunNotNeededWhenCool) {
	Sensor::setMockValue(SensorType::Rpm, 0);
	Sensor::setMockValue(SensorType::Clt, 85);
	pdmStatus(0);
	EXPECT_EQ(afterRunSeconds(), 0);
}

TEST_F(ExigePdm, FrozenPdmStatusIsIgnored) {
	Sensor::setMockValue(SensorType::Rpm, 0);
	Sensor::setMockValue(SensorType::Clt, 100);
	const uint8_t keyOn[8] = { 0, 2 << 4, 0, 0, 0, 0, 0, 7 };
	const uint8_t keyOffSameCounter[8] = { 0, 0, 0, 0, 0, 0, 0, 7 };
	dut.onStatus(keyOn);
	dut.onStatus(keyOffSameCounter);
	EXPECT_EQ(afterRunSeconds(), 0);
}
