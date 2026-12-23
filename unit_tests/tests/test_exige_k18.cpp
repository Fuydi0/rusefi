/**
 * @file test_exige_k18.cpp
 *
 * Base tune of the Exige project (firmware/config/engines/exige_k18.cpp): checks what it does to the engine rather
 * than the values it holds.
 */

#include "pch.h"

#include "alphan_airmass.h"
#include "fuel_math.h"
#include "script_impl.h"

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

namespace {

// Fuel of the car: 85 % ethanol, blended by the ECU from gasoline and ethanol
constexpr float E85_STOICH = 0.15f * 14.7f + 0.85f * 9.0f;

class IdlingController : public MockIdleController {
public:
	bool isIdlingOrTaper() const override {
		return true;
	}
};

class ExigeK18 : public testing::Test {
protected:
	void SetUp() override {
		// the test helper puts simulated air in its place
		setAlgorithm(engine_load_mode_e::LM_ALPHA_N);

		Sensor::setMockValue(SensorType::AirboxPressure, STD_ATMOSPHERE);
		Sensor::setMockValue(SensorType::BarometricPressure, STD_ATMOSPHERE);
		Sensor::setMockValue(SensorType::Iat, 20);
		Sensor::setMockValue(SensorType::Clt, 90);
		Sensor::setMockValue(SensorType::BatteryVoltage, 13.5f);
		Sensor::setMockValue(SensorType::FuelEthanolPercent, 85);
		Sensor::setMockValue(SensorType::FuelPressureInjector, 400);
		Sensor::setMockValue(SensorType::OilPressure, 400);
		// full throttle is the hardest case for the injectors: no vacuum helps them
		Sensor::setMockValue(SensorType::Map, STD_ATMOSPHERE);
	}

	void run(float rpm, float throttle) {
		Sensor::setMockValue(SensorType::Rpm, rpm);
		Sensor::setMockValue(SensorType::Tps1, throttle);
		Sensor::setMockValue(SensorType::DriverThrottleIntent, throttle);
		Sensor::setMockValue(SensorType::AcceleratorPedal, throttle);
		engine->rpmCalculator.setRpmValue(rpm);
		engine->periodicSlowCallback();
		engine->periodicFastCallback();
	}

	EngineTestHelper eth{engine_type_e::EXIGE_K18};
};

} // namespace

TEST_F(ExigeK18, Identity) {
	resetConfigurationExt(engine_type_e::EXIGE_K18);
	EXPECT_EQ(engine_load_mode_e::LM_ALPHA_N, engineConfiguration->fuelAlgorithm);
	EXPECT_EQ(engine_type_e::EXIGE_K18, engineConfiguration->engineType);
	EXPECT_STREQ("Exige S1", engineConfiguration->vehicleName);
	EXPECT_EQ(trigger_type_e::TT_ROVER_K_4_11_5_12, engineConfiguration->trigger.type);
	EXPECT_EQ(FO_1_3_4_2, engineConfiguration->firingOrder);
	EXPECT_EQ(4u, engineConfiguration->cylindersCount);
	// spark first, fuel only once the timing is checked
	EXPECT_TRUE(engineConfiguration->isIgnitionEnabled);
	EXPECT_FALSE(engineConfiguration->isInjectionEnabled);
}

// Air per cylinder and per cycle given by the engine simulation of the project at full throttle
TEST_F(ExigeK18, FullThrottleAirAndFuelMatchTheSimulation) {
	static constexpr struct {
		float rpm;
		float airMg;
	} simulated[] = {
		{3500, 452.2f}, {4000, 538.9f}, {4500, 585.5f}, {5000, 554.4f}, {5500, 591.1f},
		{6000, 644.8f}, {6500, 634.6f}, {7000, 620.3f}, {7500, 619.9f}, {8000, 600.4f},
	};

	for (const auto& point : simulated) {
		SCOPED_TRACE(point.rpm);
		run(point.rpm, 100);
		EXPECT_NEAR(point.airMg, 1000 * engine->fuelComputer.sdAirMassInOneCylinder, 0.005f * point.airMg);

		// target lambda 0.85 at full throttle
		const float fuelMg = point.airMg / (E85_STOICH * 0.85f);
		EXPECT_NEAR(fuelMg, 1000 * engine->engineState.injectionMass[0], 0.015f * fuelMg);
	}
}

// A scoop that raises the airbox pressure, hot air: the air mass has to follow
TEST_F(ExigeK18, AirFollowsAirboxPressureAndTemperature) {
	run(6000, 100);
	const float reference = engine->fuelComputer.sdAirMassInOneCylinder;

	Sensor::setMockValue(SensorType::AirboxPressure, 1.03f * STD_ATMOSPHERE);
	run(6000, 100);
	EXPECT_NEAR(1.03f, engine->fuelComputer.sdAirMassInOneCylinder / reference, EPS3D);

	Sensor::setMockValue(SensorType::AirboxPressure, STD_ATMOSPHERE);
	Sensor::setMockValue(SensorType::Iat, 50);
	run(6000, 100);
	EXPECT_NEAR(293.0f / 323, engine->fuelComputer.sdAirMassInOneCylinder / reference, EPS3D);
}

// Both rows of injectors keep some margin everywhere, on the most demanding fuel
TEST_F(ExigeK18, InjectorsHaveMarginEverywhere) {
	float worst[2] = {};
	for (int throttle = 0; throttle <= 100; throttle++) {
		for (int rpm = 1000; rpm <= 8000; rpm += 250) {
			run(rpm, throttle);
			worst[0] = maxF(worst[0], getInjectorDutyCycle(rpm));
			worst[1] = maxF(worst[1], getInjectorDutyCycleStage2(rpm));

			const float upperPulse = engine->engineState.injectionDurationStage2;
			if (engine->engineState.injectionStage2Fraction > 0) {
				// The ECU corrects the short pulses of the lower row only. If the upper row lacks as much fuel on
				// short pulses, the total must not miss more than 1 % of it.
				const auto& upper = *engine->module<InjectorModelSecondary>();
				const float open = upperPulse - upper.getDeadtime();
				const auto& p = engineConfiguration->injectorCorrectionPolynomial;
				const float missingMs = open < 1 ? p[0] + open * (p[1] + open * (p[2] + open * p[3])) : 0;
				const float missing = upper.getFuelMassForDuration(missingMs) / engine->engineState.injectionMass[0];
				EXPECT_LT(missing, 0.01f) << throttle << " % at " << rpm << " rpm";
			} else {
				EXPECT_EQ(0, upperPulse);
			}
		}
	}
	printf("Injector duty, worst case: lower row %.0f %%, upper row %.0f %%\n", worst[0], worst[1]);
	EXPECT_LT(worst[0], 80);
	EXPECT_LT(worst[1], 80);
	// The two rows share the work
	EXPECT_NEAR(worst[0], worst[1], 10);
}

// What both rows deliver together has to be the fuel that was asked for, with or without the upper row
TEST_F(ExigeK18, BothRowsTogetherDeliverTheFuelAskedFor) {
	// Points where both rows are out of the short pulses, which have their own correction
	for (float throttle : {40.0f, 50.0f, 65.0f, 100.0f}) {
		for (float rpm : {2000.0f, 4000.0f, 4750.0f, 5500.0f, 7000.0f}) {
			SCOPED_TRACE(testing::Message() << throttle << " % at " << rpm << " rpm");
			run(rpm, throttle);
			const auto& primary = *engine->module<InjectorModelPrimary>();
			const auto& secondary = *engine->module<InjectorModelSecondary>();
			const float upperPulse = engine->engineState.injectionDurationStage2;
			const float delivered =
				primary.getFuelMassForDuration(engine->engineState.injectionDuration - primary.getDeadtime())
				+ (upperPulse > 0 ? secondary.getFuelMassForDuration(upperPulse - secondary.getDeadtime()) : 0);
			EXPECT_NEAR(1, delivered / engine->engineState.injectionMass[0], 0.01f);
		}
	}
}

TEST_F(ExigeK18, IdleFuelFollowsManifoldPressure) {
	IdlingController idler;
	engine->engineModules.get<IdleController>().set(&idler);

	auto fill = [this](float map) {
		Sensor::setMockValue(SensorType::Map, map);
		run(950, 0);
		return 100 * 1000 * engine->fuelComputer.sdAirMassInOneCylinder / 540.8f;
	};
	EXPECT_NEAR(13.6f, fill(30), 0.3f);
	EXPECT_NEAR(20.9f, fill(45), 0.3f);
	EXPECT_NEAR(42, fill(80), 0.3f);

	// sensor lost: back to the throttle, not to an empty cylinder
	Sensor::setInvalidMockValue(SensorType::Map);
	run(950, 0);
	const float lost = 100 * 1000 * engine->fuelComputer.sdAirMassInOneCylinder / 540.8f;
	EXPECT_GT(lost, 20);
	EXPECT_LT(lost, 28);
}

TEST_F(ExigeK18, TimingAndMixtureStayCautious) {
	for (int throttle = 0; throttle <= 100; throttle += 5) {
		for (int rpm = 1000; rpm <= 8000; rpm += 250) {
			SCOPED_TRACE(testing::Message() << throttle << " % at " << rpm << " rpm");
			const float advance = interpolate3d(
				config->ignitionTable, config->ignitionLoadBins, throttle, config->ignitionRpmBins, rpm);
			const float fullThrottleAdvance = interpolate3d(
				config->ignitionTable, config->ignitionLoadBins, 100, config->ignitionRpmBins, rpm);
			const float lambda = interpolate3d(
				config->lambdaTable, config->lambdaLoadBins, throttle, config->lambdaRpmBins, rpm);
			EXPECT_GE(advance, fullThrottleAdvance - 0.1f);
			EXPECT_LE(advance, 36.1f);
			EXPECT_GE(lambda, 0.84f);
			EXPECT_LE(lambda, 0.96f);
			if (throttle == 100) {
				EXPECT_LE(advance, 24.1f);
				EXPECT_NEAR(0.85f, lambda, EPS2D);
			}
		}
	}
}

TEST_F(ExigeK18, ColdAndHotEngineAreLimited) {
	auto limit = [] {
		return interpolate2d(Sensor::getOrZero(SensorType::Clt), config->cltRevLimitRpmBins, config->cltRevLimitRpm);
	};
	EXPECT_TRUE(engineConfiguration->useCltBasedRpmLimit);
	Sensor::setMockValue(SensorType::Clt, 10);
	EXPECT_NEAR(4500, limit(), 1);
	Sensor::setMockValue(SensorType::Clt, 90);
	EXPECT_NEAR(7300, limit(), 1);
	Sensor::setMockValue(SensorType::Clt, 115);
	EXPECT_NEAR(4000, limit(), 1);
	// the throttle is closed by the time the cut comes
	EXPECT_LE(engineConfiguration->etbRevLimitStart + engineConfiguration->etbRevLimitRange, engineConfiguration->rpmHardLimit);
}

TEST_F(ExigeK18, ManifoldPressureSensorCurve) {
	// Datasheet of the Bosch PSA-N: V = -0.00416 + 4.04162 * bar
	for (float kpa : {20.0f, 50.0f, 101.3f}) {
		const float volts = -0.00416f + 4.04162f * kpa / 100;
		const float read = interpolateMsg("map",
			engineConfiguration->mapLowValueVoltage, engineConfiguration->map.sensor.lowValue,
			engineConfiguration->mapHighValueVoltage, engineConfiguration->map.sensor.highValue, volts);
		EXPECT_NEAR(kpa, read, 0.1f);
	}
}

// The scripts look for their data by name and go on without it when it is missing: a typing mistake would stay silent
TEST_F(ExigeK18, EveryNameUsedByTheScriptsExists) {
	const auto folder = std::filesystem::path(__FILE__).parent_path() / "../../exige/lua";
	const std::regex call("find(Setting|CurveIndex|TableIndex)\\(\"([A-Za-z0-9]+)\"");
	// a misspelled sensor reads nil forever: the protection that needs it would never act
	const std::regex sensorName("(?:getSensor\\(|newSensor\\(|name = )\"([A-Za-z0-9]+)\"");
	size_t found = 0;
	size_t sensors = 0;
	for (const auto& entry : std::filesystem::directory_iterator(folder)) {
		if (entry.path().extension() != ".lua") {
			continue;
		}
		std::ifstream in(entry.path());
		std::stringstream buffer;
		buffer << in.rdbuf();
		const std::string content = buffer.str();
		for (std::sregex_iterator it(content.begin(), content.end(), call), end; it != end; ++it) {
			const std::string kind = (*it)[1];
			const std::string name = (*it)[2];
			SCOPED_TRACE(name);
			found++;
			if (kind == "Setting") {
				EXPECT_TRUE(getSettingIndexByName(name.c_str()));
			} else if (kind == "CurveIndex") {
				EXPECT_TRUE(getCurveIndexByName(name.c_str()));
			} else {
				EXPECT_TRUE(getTableIndexByName(name.c_str()));
			}
		}
		for (std::sregex_iterator it(content.begin(), content.end(), sensorName), end; it != end; ++it) {
			// "EGT" .. i
			const std::string name = (*it)[1] == "EGT" ? "EGT5" : (*it)[1].str();
			sensors++;
			EXPECT_NE(SensorType::Invalid, findSensorTypeByName(name.c_str())) << name;
		}
	}
	EXPECT_EQ(10u, found);
	EXPECT_LT(10u, sensors);

	// read by exige_pdm.cpp
	for (const char* name : {"FanDuty", "Fan2Duty", "WaterPumpDuty"}) {
		auto curve = getCurveIndexByName(name);
		ASSERT_TRUE(curve) << name;
		EXPECT_NEAR(100, getCurveValue(curve.Value, 120), EPS2D) << name;
	}
}
