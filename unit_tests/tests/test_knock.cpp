#include "pch.h"

#include "knock_logic.h"
#include "spark_logic.h"

using ::testing::StrEq;
using ::testing::ThrowsMessage;

struct MockKnockController : public KnockControllerBase {
	float getKnockThreshold() const override {
		// Knock threshold of 20dBv
		return 20;
	}

	float getMaximumRetard() const override {
		// Maximum 8 degrees retarded
		return 8;
	}
};

TEST(Knock, frequencyApproximation) {
  // that's first harmonic while default is knockDetectionUseDoubleFrequency for second harmonic
  ASSERT_NEAR(7.3456, bore2frequency(78/*mm*/), EPS2D);
}

TEST(Knock, InvalidFrequencyIsIgnoredWhenDisabled) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->enableSoftwareKnock = false;
	engineConfiguration->knockFrequency = 7.5f;

	EXPECT_TRUE(validateConfigOnStartUpOrBurn());
}

TEST(Knock, InvalidFrequencyIsRejectedWhenEnabled) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->enableSoftwareKnock = true;
	engineConfiguration->knockFrequency = 7.5f;

	EXPECT_FATAL_ERROR(validateConfigOnStartUpOrBurn());
}

TEST(Knock, SensingDisabledIsAcceptedOnBurn) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->enableSoftwareKnock = false;

	EXPECT_TRUE(validateConfigOnStartUpOrBurn(false));
}

TEST(Knock, SensingEnabledOnStartup) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->enableSoftwareKnock = true;

	for (float frequency : {0.0f, 7500.0f}) {
		engineConfiguration->knockFrequency = frequency;
		EXPECT_THAT([] { validateConfigOnStartUpOrBurn(); },
			ThrowsMessage<std::logic_error>(StrEq(
				"Knock sensing is enabled but this firmware does not support software knock")));
		EXPECT_TRUE(engineConfiguration->enableSoftwareKnock);
	}
}

TEST(Knock, SensingEnabledOnBurn) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->enableSoftwareKnock = true;

	for (float frequency : {0.0f, 7500.0f}) {
		engineConfiguration->knockFrequency = frequency;
		EXPECT_THAT([] { validateConfigOnStartUpOrBurn(false); },
			ThrowsMessage<std::logic_error>(StrEq(
				"Knock sensing is enabled but this firmware does not support software knock")));
		EXPECT_TRUE(engineConfiguration->enableSoftwareKnock);
	}
}

TEST(Knock, Retards) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);

	// Aggression of 10%
	engineConfiguration->knockRetardAggression = 10;
	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	setArrayValues(engine->engineState.timingAdvance, 0.0f);

	MockKnockController dut;
	dut.onFastCallback();

	// No retard unless we knock
	ASSERT_FLOAT_EQ(dut.getKnockRetard(), 0);

	// Need to call onFastCallback once to update thresholds from the Mock
	dut.onFastCallback();

	// Send some weak knocks, should yield no response
	for (size_t i = 0; i < 10; i++) {
		dut.onKnockSenseCompleted(0, 10, 0);
	}

	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 0);

	// Send a strong knock!
	dut.onKnockSenseCompleted(0, 30, 0);

	// Should retard 10% of the distance between current timing (0) and "minimum" (-20)
	// dist = 0 - (-20) = 20. 10% of 20 = 2.
	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 2);

	// Send tons of strong knocks, make sure we don't go over the configured limit
	for (size_t i = 0; i < 100; i++) {
		dut.onKnockSenseCompleted(0, 30, 0);
	}

	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 8);
}

TEST(Knock, Reapply) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setArrayValues(engine->engineState.timingAdvance, 0.0f);

	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	MockKnockController dut;
	dut.onFastCallback();

	// Aggression of 10%
	engineConfiguration->knockRetardAggression = 10;
	// Apply 1 degree/second
	engineConfiguration->knockRetardReapplyRate = 1;

	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	// Send a strong knock!
	dut.onKnockSenseCompleted(0, 30, 0);

	// Should retard 10% of the distance between current timing (0) and "minimum" (-20)
	// dist = 0 - (-20) = 20. 10% of 20 = 2.
	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 2);

	constexpr auto fastPeriodSec = FAST_CALLBACK_PERIOD_MS / 1000.0f;

	// call the fast callback, should reapply 1 degree * callback period
	dut.onFastCallback();
	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 2 - 1.0f * fastPeriodSec);

	// 10 updates total
	for (size_t i = 0; i < 9; i++) {
		dut.onFastCallback();
	}
	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 2 - 10 * 1.0f * fastPeriodSec);

	// Spend a long time without knock
	for (size_t i = 0; i < 1000; i++) {
		dut.onFastCallback();
	}

	// Should have no knock retard
	EXPECT_FLOAT_EQ(dut.getKnockRetard(), 0);
}

TEST(Knock, FuelTrim) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setArrayValues(engine->engineState.timingAdvance, 0.0f);

	// Aggression of 10%
	engineConfiguration->knockFuelTrimAggression = 10;
	engineConfiguration->knockFuelTrim = 30;
	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	MockKnockController dut;
	dut.onFastCallback();

	// No trim unless we knock
	ASSERT_FLOAT_EQ(dut.getFuelTrimMultiplier(), 1.0);

	// Need to call onFastCallback once to update thresholds from the Mock
	dut.onFastCallback();

	// Send some weak knocks, should yield no response
	for (size_t i = 0; i < 10; i++) {
		dut.onKnockSenseCompleted(0, 10, 0);
	}

	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), 1.0);

	// Send a strong knock!
	dut.onKnockSenseCompleted(0, 30, 0);

	// 30% * 10% = 3% = 0.03
	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), 1.03f);

	// Send tons of strong knocks, make sure we don't go over the configured limit
	for (size_t i = 0; i < 100; i++) {
		dut.onKnockSenseCompleted(0, 30, 0);
	}

	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), 1.3f);
}

TEST(Knock, FuelTrimReapply) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setArrayValues(engine->engineState.timingAdvance, 0.0f);

	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	MockKnockController dut;
	dut.onFastCallback();

	// Aggression of 100%
	engineConfiguration->knockFuelTrimAggression = 10;
	// Apply 1%/second
	engineConfiguration->knockFuelTrimReapplyRate = 1;

  // fuel trim 30%
	engineConfiguration->knockFuelTrim = 30;

	// disable suppress for test
	engineConfiguration->knockSuppressMinTps = 0;

	// Send a strong knock!
	dut.onKnockSenseCompleted(0, 30, 0);

  // 100% trim
  float trim = 1.03f;

	// Should retard 100% of the distance between current timing and "maximum"
	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), trim);

	constexpr auto fastPeriodSec = FAST_CALLBACK_PERIOD_MS / 1000.0f;

	// call the fast callback, should reapply 1% trim * callback period
	dut.onFastCallback();
	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), trim - 0.01f * fastPeriodSec);

	// 10 updates total
	for (size_t i = 0; i < 9; i++) {
		dut.onFastCallback();
	}
	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), trim - 10 * 0.01f * fastPeriodSec);

	// Spend a long time without knock
	for (size_t i = 0; i < 2000; i++) {
		dut.onFastCallback();
	}

	// Should have no knock retard
	EXPECT_FLOAT_EQ(dut.getFuelTrimMultiplier(), 1.0);
}

// Coverage for knock cylinder attribution with a non-sequential firing order.
// Knock gains, sensor channel selection and per-cylinder knock levels are all indexed
// by physical cylinder, so knock sensing should receive the cylinder that just fired.
static void checkKnockCylinderAttribution(ignition_mode_e ignitionMode) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->cylindersCount = 4;
	engineConfiguration->firingOrder = FO_1_3_4_2;
	engineConfiguration->ignitionMode = ignitionMode;
	engineConfiguration->isIgnitionEnabled = true;

	constexpr float rpm = 3000;
	engine->rpmCalculator.setRpmValue(rpm);
	ASSERT_EQ(RUNNING, engine->rpmCalculator.getState());
	engine->ignitionState.updateDwell(rpm, false);
	setArrayValues(engine->engineState.timingAdvance, 10.0f);
	initializeIgnitionActions();
	ASSERT_TRUE(engine->ignitionEvents.isReady);

	int reportedCylinder = -1;
	engine->onSparkFireKnockSenseForTests = [&](uint8_t cylinderNumber) {
		reportedCylinder = cylinderNumber;
	};

	// Firing order 1-3-4-2: position 1 fires cylinder 3 (index 2), position 3 fires cylinder 2 (index 1)
	constexpr int expectedCylinder[] = { 0, 2, 3, 1 };
	for (size_t position = 0; position < 4; position++) {
		auto& event = engine->ignitionEvents.elements[position];

		reportedCylinder = -1;
		fireSparkAndPrepareNextSchedule(&event);

		EXPECT_EQ(expectedCylinder[position], reportedCylinder) << "position " << position;
	}

	engine->onSparkFireKnockSenseForTests = nullptr;
}

TEST(Knock, SparkReportsPhysicalCylinderToKnockSensingIndividualCoils) {
	checkKnockCylinderAttribution(IM_INDIVIDUAL_COILS);
}

// With wasted spark, coilIndex only names the coil pair, so it cannot stand in for the cylinder
TEST(Knock, SparkReportsPhysicalCylinderToKnockSensingWastedSpark) {
	checkKnockCylinderAttribution(IM_WASTED_SPARK);
}

namespace {

// Four cylinders, 1-3-4-2, 20 degrees of base timing. Knock sensing answers from the test:
// each spark opens one listening window, and the test decides which level the sensor heard.
class KnockResponse : public ::testing::Test {
protected:
	static constexpr float QUIET = -40;
	static constexpr float KNOCK = -10;

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
	KnockController& knock = *engine->module<KnockController>();

	void SetUp() override {
		engineConfiguration->cylindersCount = 4;
		engineConfiguration->firingOrder = FO_1_3_4_2;
		engineConfiguration->timingMode = TM_DYNAMIC;
		engineConfiguration->knockRetardAggression = 10;
		engineConfiguration->knockRetardReapplyRate = 1;
		engineConfiguration->knockSuppressMinTps = 10;
		setTable(config->ignitionTable, 20.0f);
		setTable(config->maxKnockRetardTable, 8.0f);
		setArrayValues(config->knockBaseNoise, -20);

		Sensor::setMockValue(SensorType::Tps1, 60);
		Sensor::setMockValue(SensorType::DriverThrottleIntent, 60);
		setRpm(3000);
		fast();
	}

	void setRpm(float rpm) {
		Sensor::setMockValue(SensorType::Rpm, rpm);
		engine->rpmCalculator.setRpmValue(rpm);
	}

	// The two halves of the 200 Hz loop which matter here: knock control, then timing.
	void fast() {
		knock.onFastCallback();
		engine->engineState.periodicFastCallback();
	}

	// One spark and what the sensor then heard. cylinder is the physical cylinder, from 0.
	bool fire(uint8_t cylinder, float level) {
		engine->onSparkFireKnockSense(cylinder, getTimeNowNt());
		return knock.onKnockSenseCompleted(cylinder, level, getTimeNowNt());
	}

	float timing(size_t cylinder) {
		return engine->engineState.timingAdvance[cylinder];
	}
};

} // namespace

TEST_F(KnockResponse, OneKnockingCylinderRetardsAllOfThem) {
	const float before = timing(0);

	EXPECT_TRUE(fire(2, KNOCK));
	fast();

	for (size_t i = 0; i < 4; i++) {
		EXPECT_NEAR(before - 4, timing(i), 0.1f) << "cylinder " << i + 1;
	}
}

TEST_F(KnockResponse, OnlyTheKnockingCylinderIsRetarded) {
	engineConfiguration->knockRetardPerCylinder = true;
	const float before = timing(0);

	EXPECT_TRUE(fire(2, KNOCK));
	fast();

	EXPECT_NEAR(before, timing(0), 0.01f);
	EXPECT_NEAR(before, timing(1), 0.01f);
	EXPECT_NEAR(before - 4, timing(2), 0.1f);
	EXPECT_NEAR(before, timing(3), 0.01f);

	// the existing gauge shows the worst cylinder, the new ones show each of them
	EXPECT_NEAR(4, knock.getKnockRetard(), 0.1f);
	EXPECT_NEAR(4, knock.m_knockRetardCyl[2], 0.1f);
	EXPECT_NEAR(0, knock.m_knockRetardCyl[0], 0.01f);
	EXPECT_EQ(1, knock.m_knockCountCyl[2]);
	EXPECT_EQ(0, knock.m_knockCountCyl[0]);
}

TEST_F(KnockResponse, EachCylinderIsLimitedAndRecoversOnItsOwn) {
	engineConfiguration->knockRetardPerCylinder = true;

	for (int i = 0; i < 100; i++) {
		fire(2, KNOCK);
	}
	fast();
	EXPECT_NEAR(8, knock.getCylinderKnockRetard(2), 0.02f);

	// one more knock elsewhere, one second later
	const int callbacksPerSecond = 1000 / FAST_CALLBACK_PERIOD_MS;
	for (int i = 0; i < callbacksPerSecond; i++) {
		fast();
	}
	fire(0, KNOCK);
	fast();

	EXPECT_NEAR(7, knock.getCylinderKnockRetard(2), 0.05f);
	EXPECT_NEAR(4, knock.getCylinderKnockRetard(0), 0.1f);
	EXPECT_NEAR(0, knock.getCylinderKnockRetard(1), 0.01f);

	for (int i = 0; i < 8 * callbacksPerSecond; i++) {
		fast();
	}
	EXPECT_EQ(0, knock.getKnockRetard());
	EXPECT_FALSE(knock.hasKnockRetardNow);
}

TEST_F(KnockResponse, ClosedThrottleClearsEveryCylinder) {
	engineConfiguration->knockRetardPerCylinder = true;
	fire(2, KNOCK);

	Sensor::setMockValue(SensorType::Tps1, 5);
	fast();

	EXPECT_EQ(0, knock.getCylinderKnockRetard(2));
	EXPECT_EQ(0, knock.getKnockRetard());
	EXPECT_FALSE(knock.hasKnockRetardNow);
}

TEST_F(KnockResponse, LostThrottleSensorKeepsTheProtection) {
	Sensor::setInvalidMockValue(SensorType::Tps1);
	fire(2, KNOCK);
	fast();

	EXPECT_NEAR(4, knock.getKnockRetard(), 0.1f);
}

TEST_F(KnockResponse, UnknownCylinderIsIgnored) {
	EXPECT_FALSE(fire(MAX_CYLINDER_COUNT, KNOCK));
	EXPECT_EQ(0, knock.getKnockRetard());
}

TEST_F(KnockResponse, RecentKnockIndicatorLightsForHalfASecond) {
	EXPECT_FALSE(knock.hasKnockRecently);

	EXPECT_TRUE(fire(2, KNOCK));
	fast();
	EXPECT_TRUE(knock.hasKnockRecently);

	eth.moveTimeForwardMs(600);
	fast();
	EXPECT_FALSE(knock.hasKnockRecently);
}

TEST_F(KnockResponse, EveryCombustionIsLogged) {
	fire(0, -25.3f);
	EXPECT_NEAR(-25.3f, knock.m_knockRawCyl[0], 0.06f);
	EXPECT_EQ(1, knock.m_knockWindowsCyl[0]);

	eth.moveTimeForwardMs(20);
	fire(0, QUIET);

	// the gauge still holds the peak, the raw level does not
	EXPECT_EQ(-25, knock.m_knockCyl[0]);
	EXPECT_NEAR(QUIET, knock.m_knockRawCyl[0], 0.06f);
	EXPECT_EQ(2, knock.m_knockWindowsCyl[0]);
}

namespace {

class KnockSensorCheck : public KnockResponse {
protected:
	void SetUp() override {
		engineConfiguration->enableSoftwareKnock = true;
		engineConfiguration->knockSensorMinLevel = -60;
		engineConfiguration->knockSensorCheckRpm = 3000;
		engineConfiguration->knockSensorLostRetard = 5;
		KnockResponse::SetUp();
	}

	// level per physical cylinder
	void run(int cycles, float cyl1, float cyl2, float cyl3, float cyl4) {
		const float level[] = { cyl1, cyl2, cyl3, cyl4 };
		for (int cycle = 0; cycle < cycles; cycle++) {
			for (uint8_t cylinder : { 0, 2, 3, 1 }) {
				fire(cylinder, level[cylinder]);
			}
			fast();
		}
	}
};

} // namespace

TEST_F(KnockSensorCheck, WorkingSensorIsLeftAlone) {
	const float before = timing(0);
	run(500, QUIET, QUIET, QUIET, QUIET);

	EXPECT_FALSE(knock.isKnockSensorLost);
	EXPECT_NEAR(before, timing(0), 0.01f);
	EXPECT_EQ(0, eth.getWarningCounter());
}

TEST_F(KnockSensorCheck, SilentSensorRetardsAllCylindersUntilTheEngineStops) {
	for (bool perCylinder : { false, true }) {
		engineConfiguration->knockRetardPerCylinder = perCylinder;
		const float before = timing(0);

		run(49, -100, -100, -100, -100);
		EXPECT_FALSE(knock.isKnockSensorLost);
		EXPECT_NEAR(before, timing(0), 0.01f);

		run(2, -100, -100, -100, -100);
		EXPECT_TRUE(knock.isKnockSensorLost);
		for (size_t i = 0; i < 4; i++) {
			EXPECT_NEAR(before - 5, timing(i), 0.05f) << "cylinder " << i + 1;
		}

		// a loose connector does not get the timing back on the move
		run(500, QUIET, QUIET, QUIET, QUIET);
		EXPECT_TRUE(knock.isKnockSensorLost);
		EXPECT_NEAR(before - 5, timing(0), 0.05f);

		setRpm(0);
		fast();
		EXPECT_FALSE(knock.isKnockSensorLost);

		setRpm(3000);
		run(1100, QUIET, QUIET, QUIET, QUIET);
		EXPECT_NEAR(before, timing(0), 0.01f);
	}

	EXPECT_NE(nullptr, eth.recentWarnings()->find(ObdCode::OBD_Knock_Sensor_1_Circuit_Low));
}

// With two sensors on one input, losing one of them only silences the cylinders next to it
TEST_F(KnockSensorCheck, OneDeafCylinderIsEnough) {
	run(51, QUIET, QUIET, -100, QUIET);
	EXPECT_TRUE(knock.isKnockSensorLost);
}

TEST_F(KnockSensorCheck, SensingWhichStoppedCountsAsLost) {
	for (int cycle = 0; cycle < 51; cycle++) {
		engine->onSparkFireKnockSense(0, getTimeNowNt());
		fast();
	}
	EXPECT_TRUE(knock.isKnockSensorLost);
}

TEST_F(KnockSensorCheck, IgnitionCutIsNotALostSensor) {
	for (int i = 0; i < 1000; i++) {
		eth.moveTimeForwardMs(5);
		fast();
	}
	EXPECT_FALSE(knock.isKnockSensorLost);
}

TEST_F(KnockSensorCheck, OnlyCheckedWhereTheEngineIsLoud) {
	setRpm(2900);
	run(200, -100, -100, -100, -100);
	EXPECT_FALSE(knock.isKnockSensorLost);

	setRpm(3000);
	Sensor::setMockValue(SensorType::Tps1, 5);
	run(200, -100, -100, -100, -100);
	EXPECT_FALSE(knock.isKnockSensorLost);
}

TEST_F(KnockSensorCheck, NoCheckWithoutARetardToApply) {
	engineConfiguration->knockSensorLostRetard = 0;
	const float before = timing(0);
	run(200, -100, -100, -100, -100);

	EXPECT_FALSE(knock.isKnockSensorLost);
	EXPECT_NEAR(before, timing(0), 0.01f);
	EXPECT_EQ(0, eth.getWarningCounter());
}
