/*
 * @file vvl_controller_oil_pressure_condition.cpp
 *
 * Oil pressure condition and activation hysteresis of the switched cam control
 */

#include "pch.h"

namespace {
	class VvlOilPressureTest : public testing::Test {
	protected:
		void SetUp() override {
			engineConfiguration->vvlControlEnabled = true;
			engineConfiguration->vvlController = {};
			engineConfiguration->vvlController.activationRpm = 6200;
			engineConfiguration->vvlController.deactivationRpm = 9000;
		}

		bool isOn(float rpm) {
			engine->rpmCalculator.setRpmValue(rpm);
			engine->module<VvlController>().unmock().onSlowCallback();
			return enginePins.vvlRelay.getLogicValue();
		}

		EngineTestHelper eth{engine_type_e::TEST_ENGINE};
	};
} // namespace

TEST_F(VvlOilPressureTest, NoConditionByDefault) {
	Sensor::setInvalidMockValue(SensorType::OilPressure);
	EXPECT_TRUE(isOn(7000));
}

TEST_F(VvlOilPressureTest, LowOrUnknownPressureKeepsTheSmallCam) {
	engineConfiguration->vvlController.minimumOilPressure = 250;

	Sensor::setMockValue(SensorType::OilPressure, 249);
	EXPECT_FALSE(isOn(7000));
	Sensor::setMockValue(SensorType::OilPressure, 250);
	EXPECT_TRUE(isOn(7000));
	Sensor::setInvalidMockValue(SensorType::OilPressure);
	EXPECT_FALSE(isOn(7000));
}

TEST_F(VvlOilPressureTest, ActivationWithoutWindow) {
	EXPECT_FALSE(isOn(6199));
	EXPECT_TRUE(isOn(6200));
	EXPECT_FALSE(isOn(6199));
}

TEST_F(VvlOilPressureTest, ActivationWindow) {
	engineConfiguration->vvlController.activationRpmWindow = 200;

	EXPECT_FALSE(isOn(6100));
	EXPECT_TRUE(isOn(6200));
	EXPECT_TRUE(isOn(6000));
	EXPECT_FALSE(isOn(5999));
	EXPECT_FALSE(isOn(6100));

	// the upper limit wins over the window
	EXPECT_TRUE(isOn(6200));
	EXPECT_FALSE(isOn(9000));

	// engine stopped: starts again from the small cam
	EXPECT_FALSE(isOn(0));
	EXPECT_FALSE(isOn(6100));
}
