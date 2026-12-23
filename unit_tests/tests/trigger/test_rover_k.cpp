/**
 * @file test_rover_k.cpp
 *
 * The two common flywheels of the Rover K-Series: 14-3-13-2 (TT_ROVER_K) and 4-11-5-12
 * (TT_ROVER_K_4_11_5_12). See docs/triggers/rover-k-series.md
 */

#include "pch.h"
#include "trigger_decoder.h"

#include <vector>

namespace {
constexpr int toothPitch = 10;
constexpr int positions = 360 / toothPitch;
constexpr int toothCount = 32;

// Independent transcription of the wheels: angles of the empty positions, in crank degrees after TDC of
// cylinders 1 and 4. Do not use the production shape to generate the input: wrong geometry must fail tests.
const std::vector<int> emptyOn_4_11_5_12 = {0, 120, 180, 310};
const std::vector<int> emptyOn_14_3_13_2 = {30, 60, 210, 250};

std::vector<int> teethOf(const std::vector<int>& empty) {
	std::vector<int> teeth;
	for (int i = 0; i < positions; i++) {
		const int angle = i * toothPitch;
		if (std::find(empty.begin(), empty.end(), angle) == empty.end()) {
			teeth.push_back(angle);
		}
	}
	return teeth;
}

int gapBefore(const std::vector<int>& teeth, int index) {
	return index == 0 ? teeth.front() + 360 - teeth.back() : teeth[index] - teeth[index - 1];
}

struct Wheel {
	trigger_type_e type;
	std::vector<int> teeth;
	int syncTooth;
};

Wheel makeWheel(trigger_type_e type, const std::vector<int>& empty, int syncAngle) {
	const auto teeth = teethOf(empty);
	const int syncTooth = std::find(teeth.begin(), teeth.end(), syncAngle) - teeth.begin();
	return {type, teeth, syncTooth};
}

// synchronizes on the first tooth that follows the 4-tooth run
Wheel wheel_4_11_5_12() {
	return makeWheel(trigger_type_e::TT_ROVER_K_4_11_5_12, emptyOn_4_11_5_12, 10);
}

// synchronizes on the first tooth that follows the 2-tooth run
Wheel wheel_14_3_13_2() {
	return makeWheel(trigger_type_e::TT_ROVER_K, emptyOn_14_3_13_2, 70);
}

void feed(EngineTestHelper& eth, TriggerDecoderBase& decoder, efitick_t now) {
	// The input path filters falling edges for RiseOnly before calling the decoder.
	setTimeNowNt(now);
	decoder.decodeTriggerEvent("Rover K", eth.engine.triggerCentral.triggerShape,
		nullptr, eth.engine.triggerCentral.primaryTriggerConfiguration, SHAFT_PRIMARY_RISING, now);
}

void expectPhase(const TriggerDecoderBase& decoder, const Wheel& wheel, int index) {
	ASSERT_TRUE(decoder.shaft_is_synchronized);
	EXPECT_EQ(2 * ((index - wheel.syncTooth + toothCount) % toothCount), decoder.getCurrentIndex());
}

void checkStartup(const Wheel& wheel, int start, int rpm) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	eth.setTriggerType(wheel.type);
	TriggerDecoderBase decoder("Rover K startup");
	efitick_t now = 0;
	for (int n = 0; n < 5 * toothCount; n++) {
		const int index = (start + n) % toothCount;
		now += US2NT(gapBefore(wheel.teeth, index) * 60000000LL / (360 * rpm));
		feed(eth, decoder, now);
		if (decoder.shaft_is_synchronized) {
			expectPhase(decoder, wheel, index);
		}
		// one turn plus the interval history
		if (n >= toothCount + 6) {
			ASSERT_TRUE(decoder.shaft_is_synchronized) << "event " << n;
		}
	}
	EXPECT_EQ(0u, decoder.totalTriggerErrorCounter);
}

void checkPulseFault(const Wheel& wheel, bool extraPulse) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	eth.setTriggerType(wheel.type);
	// Direct decoder calls do not update RPM. Overflow checks require running RPM.
	Sensor::setMockValue(SensorType::Rpm, 1666.67f);
	TriggerDecoderBase decoder("Rover K pulse fault");
	efitick_t now = 0;
	bool lostSync = false;
	const int faultAt = 3 * toothCount + 5;
	for (int n = 0; n < 8 * toothCount; n++) {
		const int index = n % toothCount;
		if (extraPulse && n == faultAt) {
			feed(eth, decoder, now + US2NT(100));
		}
		now += US2NT(gapBefore(wheel.teeth, index) * 100);
		if (!extraPulse && n == faultAt) {
			continue;
		}
		feed(eth, decoder, now);
		if (n >= toothCount + 6 && n < faultAt) {
			expectPhase(decoder, wheel, index);
		}
		if (n >= faultAt && !decoder.shaft_is_synchronized) {
			lostSync = true;
		}
		if (n >= 6 * toothCount) {
			expectPhase(decoder, wheel, index);
		}
	}
	EXPECT_TRUE(lostSync);
	EXPECT_GT(decoder.totalTriggerErrorCounter, 0u);
}

void expectNeverSynchronizes(trigger_type_e type, const std::vector<int>& teeth) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	eth.setTriggerType(type);
	TriggerDecoderBase decoder("Rover K wrong wheel");
	efitick_t now = 0;
	const int count = teeth.size();
	for (int n = 0; n < 10 * count; n++) {
		now += US2NT(gapBefore(teeth, n % count) * 100);
		feed(eth, decoder, now);
		ASSERT_FALSE(decoder.shaft_is_synchronized) << "event " << n;
	}
}
} // namespace

TEST(RoverK, Geometry_4_11_5_12) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	eth.setTriggerType(trigger_type_e::TT_ROVER_K_4_11_5_12);
	const auto& shape = eth.engine.triggerCentral.triggerShape;
	ASSERT_FALSE(shape.shapeDefinitionError);
	EXPECT_EQ(FOUR_STROKE_CRANK_SENSOR, shape.getWheelOperationMode());
	EXPECT_EQ(SyncEdge::RiseOnly, shape.syncEdge);
	EXPECT_FALSE(shape.needSecondTriggerInput);
	EXPECT_TRUE(shape.needsDisambiguation());
	EXPECT_FLOAT_EQ(360, shape.getCycleDuration());
	EXPECT_EQ(4, shape.gapTrackingLength);
	EXPECT_EQ(0, shape.getTriggerWaveformSynchPointIndex());

	const auto teeth = wheel_4_11_5_12().teeth;
	ASSERT_EQ(static_cast<size_t>(toothCount), teeth.size());
	ASSERT_EQ(2 * teeth.size(), shape.getSize());
	for (size_t i = 0; i < teeth.size(); i++) {
		EXPECT_FLOAT_EQ(teeth[i] + 5, shape.getSwitchAngle(2 * i));
		EXPECT_FLOAT_EQ(teeth[i] + 10, shape.getSwitchAngle(2 * i + 1));
	}
}

// Both wheels carry their own TDC angle: changing the wheel in the tune does not move the ignition timing
TEST(RoverK, ReportedTdc) {
	for (const auto& wheel : {wheel_4_11_5_12(), wheel_14_3_13_2()}) {
		SCOPED_TRACE(getTrigger_type_e(wheel.type));
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		eth.setTriggerType(wheel.type);

		EXPECT_FLOAT_EQ(360 - wheel.teeth[wheel.syncTooth], eth.engine.triggerCentral.triggerShape.tdcPosition);
	}
}

TEST(RoverK, AcquiresPhaseFromEveryToothAndSpeed) {
	for (const auto& wheel : {wheel_4_11_5_12(), wheel_14_3_13_2()}) {
		for (int rpm : {80, 200, 1000, 8000}) {
			for (int start = 0; start < toothCount; start++) {
				SCOPED_TRACE(::testing::Message() << getTrigger_type_e(wheel.type) << " start=" << start << " rpm=" << rpm);
				ASSERT_NO_FATAL_FAILURE(checkStartup(wheel, start, rpm));
			}
		}
	}
}

TEST(RoverK, TracksCrankingSpeedSwingsAndJitter) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	const auto wheel = wheel_4_11_5_12();
	eth.setTriggerType(wheel.type);
	TriggerDecoderBase decoder("Rover K cranking");
	efitick_t now = 0;
	for (int n = 0; n < 30 * toothCount; n++) {
		const int index = n % toothCount;
		// 200 RPM on average, slowed down 30 % by each compression, twice per turn
		const float swing = 1 + 0.3f * cosf(2 * wheel.teeth[index] * 3.14159f / 180);
		const float jitter = n % 2 == 0 ? 0.95f : 1.05f;
		now += US2NT(static_cast<int>(gapBefore(wheel.teeth, index) * 833.0f * swing * jitter));
		feed(eth, decoder, now);
		if (n >= toothCount + 6) {
			expectPhase(decoder, wheel, index);
		}
	}
	EXPECT_EQ(0u, decoder.totalTriggerErrorCounter);
}

// Picking the wrong flywheel must give no spark at all rather than a spark at the wrong angle
TEST(RoverK, WrongWheelNeverSynchronizes) {
	const std::vector<int> uninterrupted = teethOf({});

	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K_4_11_5_12, teethOf(emptyOn_14_3_13_2));
	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K, teethOf(emptyOn_4_11_5_12));
	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K_4_11_5_12, uninterrupted);
	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K, uninterrupted);
	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K_4_11_5_12, teethOf({0}));
	expectNeverSynchronizes(trigger_type_e::TT_ROVER_K_4_11_5_12, teethOf({0, 180}));
}

TEST(RoverK, MissingPulseIsDetectedAndCleanSignalResynchronizes) {
	checkPulseFault(wheel_4_11_5_12(), false);
}

TEST(RoverK, ExtraPulseIsDetectedAndCleanSignalResynchronizes) {
	checkPulseFault(wheel_4_11_5_12(), true);
}

TEST(RoverK, PrimaryInputReportsCrankRpmWithoutCamPhase) {
	const auto wheel = wheel_4_11_5_12();
	for (int start = 0; start < toothCount; start++) {
		SCOPED_TRACE(start);
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		eth.setTriggerType(wheel.type);
		for (int n = 0; n < 6 * toothCount; n++) {
			// Each high pulse is 5 degrees. At 100 us/degree RPM is 1666.67.
			eth.moveTimeForwardUs((gapBefore(wheel.teeth, (start + n) % toothCount) - 5) * 100);
			eth.firePrimaryTriggerRise();
			eth.moveTimeForwardUs(5 * 100);
			eth.firePrimaryTriggerFall();
		}
		EXPECT_NEAR(1666.67f, Sensor::getOrZero(SensorType::Rpm), 1.0f);
		EXPECT_TRUE(eth.engine.triggerCentral.triggerState.shaft_is_synchronized);
		// a cam signal is needed to tell cylinder 1 from cylinder 4
		EXPECT_FALSE(eth.engine.triggerCentral.triggerState.hasSynchronizedPhase());
		EXPECT_EQ(0u, eth.engine.triggerCentral.triggerState.totalTriggerErrorCounter);
	}
}
