/**
 * @file test_exige_2zz.cpp
 *
 * Base tunes of the Exige project (firmware/config/engines/exige_2zz.cpp): checks what they do to the engine rather
 * than the values they hold. Exige2zz is the original intake, Exige2zzItb the four throttles and eight injectors.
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

class ExigeTune : public testing::Test {
protected:
	ExigeTune(engine_type_e type, engine_load_mode_e airModel) : eth(type) {
		// the test helper puts simulated air in its place
		setAlgorithm(airModel);
	}

	void SetUp() override {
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

	// The torque curve published by Toyota for the original engine, turned into air. The factor (air per unit of torque)
	// comes from the engine simulation of the project, where it stays constant within 2 % over the whole range.
	// Friction: usual formula for a four-cylinder of this size. gain: what the intake may add at most.
	// Tolerance of 2 %: the filling table has fewer points than the published curve.
	void checkFullThrottle(float gain) {
		static constexpr struct {
			float rpm;
			float torqueNm;
		} published[] = {
			{2000, 148.6f}, {3200, 150.7f}, {4000, 167.9f}, {4800, 166.4f}, {5600, 155.7f}, {6800, 180}, {7600, 170.7f},
		};

		for (const auto& point : published) {
			SCOPED_TRACE(point.rpm);
			run(point.rpm, 100);
			const float krpm = point.rpm / 1000;
			const float frictionNm = (0.97f + 0.15f * krpm + 0.05f * krpm * krpm) * 14.3f;
			const float originalMg = 2.434f * (point.torqueNm + frictionNm);
			const float airMg = 1000 * engine->fuelComputer.sdAirMassInOneCylinder;
			EXPECT_GT(airMg, 0.98f * originalMg);
			EXPECT_LT(airMg, (gain + 0.02f) * originalMg);

			// target lambda 0.85 at full throttle
			const float fuelMg = airMg / (E85_STOICH * 0.85f);
			EXPECT_NEAR(fuelMg, 1000 * engine->engineState.injectionMass[0], 0.015f * fuelMg);
		}
	}

	void checkTimingAndMixture() {
		for (int load = 0; load <= 100; load += 5) {
			for (int rpm = 1000; rpm <= 8000; rpm += 250) {
				SCOPED_TRACE(testing::Message() << "load " << load << " at " << rpm << " rpm");
				const float advance = interpolate3d(
					config->ignitionTable, config->ignitionLoadBins, load, config->ignitionRpmBins, rpm);
				const float fullThrottleAdvance = interpolate3d(
					config->ignitionTable, config->ignitionLoadBins, 100, config->ignitionRpmBins, rpm);
				const float lambda =
					interpolate3d(config->lambdaTable, config->lambdaLoadBins, load, config->lambdaRpmBins, rpm);
				EXPECT_GE(advance, fullThrottleAdvance - 0.1f);
				EXPECT_LE(advance, 33.1f);
				EXPECT_GE(lambda, 0.84f);
				EXPECT_LE(lambda, 0.96f);
				if (load == 100) {
					EXPECT_LE(advance, 21.1f);
					EXPECT_NEAR(0.85f, lambda, EPS2D);
				}
			}
		}
	}

	EngineTestHelper eth;
};

class Exige2zz : public ExigeTune {
protected:
	Exige2zz() : ExigeTune(engine_type_e::EXIGE_2ZZ, engine_load_mode_e::LM_SPEED_DENSITY) {}
};

class Exige2zzItb : public ExigeTune {
protected:
	Exige2zzItb() : ExigeTune(engine_type_e::EXIGE_2ZZ_ITB, engine_load_mode_e::LM_ALPHA_N) {}
};

} // namespace

TEST_F(Exige2zz, Identity) {
	resetConfigurationExt(engine_type_e::EXIGE_2ZZ);
	EXPECT_EQ(engine_load_mode_e::LM_SPEED_DENSITY, engineConfiguration->fuelAlgorithm);
	EXPECT_FALSE(engineConfiguration->enableStagedInjection);
	EXPECT_EQ(engine_type_e::EXIGE_2ZZ, engineConfiguration->engineType);
	EXPECT_STREQ("Exige S1", engineConfiguration->vehicleName);
	EXPECT_EQ(trigger_type_e::TT_TOOTHED_WHEEL_36_2, engineConfiguration->trigger.type);
	EXPECT_EQ(VVT_TOYOTA_4_1, engineConfiguration->vvtMode[0]);
	EXPECT_EQ(FO_1_3_4_2, engineConfiguration->firingOrder);
	EXPECT_EQ(4u, engineConfiguration->cylindersCount);
	// spark first, fuel only once the timing is checked
	EXPECT_TRUE(engineConfiguration->isIgnitionEnabled);
	EXPECT_FALSE(engineConfiguration->isInjectionEnabled);
}

TEST_F(Exige2zzItb, Identity) {
	resetConfigurationExt(engine_type_e::EXIGE_2ZZ_ITB);
	EXPECT_EQ(engine_load_mode_e::LM_ALPHA_N, engineConfiguration->fuelAlgorithm);
	EXPECT_EQ(engine_type_e::EXIGE_2ZZ_ITB, engineConfiguration->engineType);
	EXPECT_EQ(trigger_type_e::TT_TOOTHED_WHEEL_36_2, engineConfiguration->trigger.type);
	EXPECT_TRUE(engineConfiguration->enableStagedInjection);
	EXPECT_TRUE(engineConfiguration->isIgnitionEnabled);
	EXPECT_FALSE(engineConfiguration->isInjectionEnabled);
}

TEST_F(Exige2zz, FullThrottleAirAndFuelMatchThePublishedTorque) {
	checkFullThrottle(1);
}

TEST_F(Exige2zzItb, FullThrottleAirAndFuelMatchThePublishedTorque) {
	// the individual throttles may only add to it, up to 8 % at high speed
	checkFullThrottle(1.07f);
}

TEST_F(Exige2zz, AirFollowsManifoldPressureAndTemperature) {
	auto air = [this](float map, float iat) {
		Sensor::setMockValue(SensorType::Map, map);
		Sensor::setMockValue(SensorType::Iat, iat);
		// the ECU limits how fast it believes the charge temperature can change
		engine->engineState.sd.tChargeK = 0;
		run(3000, 40);
		return engine->fuelComputer.sdAirMassInOneCylinder;
	};
	const float reference = air(100, 20);
	// half the pressure: a little less than half the air, burnt gas takes the rest
	EXPECT_LT(air(50, 20) / reference, 0.5f);
	EXPECT_GT(air(50, 20) / reference, 0.45f);
	EXPECT_NEAR(293.0f / 323, air(100, 50) / reference, EPS3D);
}

// Manifold pressure sensor lost: the throttle gives a believable pressure, never an empty cylinder at full throttle
TEST_F(Exige2zz, ManifoldPressureSensorLost) {
	run(6000, 100);
	const float reference = engine->fuelComputer.sdAirMassInOneCylinder;
	Sensor::setInvalidMockValue(SensorType::Map);
	run(6000, 100);
	EXPECT_NEAR(1, engine->fuelComputer.sdAirMassInOneCylinder / reference, 0.02f);
	run(6000, 0);
	EXPECT_LT(engine->fuelComputer.sdAirMassInOneCylinder / reference, 0.15f);
}

// The original injectors are made for gasoline. On E85 they are too small near the power peak: the ECU has to cut
// before the engine runs lean. exige/README.md gives these limits to the driver.
TEST_F(Exige2zz, OriginalInjectorsFeedGasolineButNotE85UpToTheRevLimit) {
	auto duty = [this](float ethanol, float rpm) {
		Sensor::setMockValue(SensorType::FuelEthanolPercent, ethanol);
		run(rpm, 100);
		return getInjectorDutyCycle(rpm);
	};
	auto worst = [&](float ethanol) {
		float result = 0;
		for (int rpm = 1000; rpm <= 8000; rpm += 100) {
			result = maxF(result, duty(ethanol, rpm));
		}
		return result;
	};
	const float cut = engineConfiguration->maxInjectorDutySustained;
	for (int ethanol = 0; ethanol <= 85; ethanol += 5) {
		float rpm = 1000;
		while (rpm < 8000 && duty(ethanol, rpm + 50) < cut) {
			rpm += 50;
		}
		printf("Original injectors, %d %% ethanol: worst duty %.0f %%, enough up to %.0f rpm\n", ethanol, worst(ethanol), rpm);
	}
	EXPECT_LT(worst(0), 80);
	EXPECT_LT(worst(20), cut);
	EXPECT_GT(worst(85), 100);
	EXPECT_LT(duty(85, 6000), cut);
	EXPECT_GT(duty(85, 6500), cut);
}

// Voltages given by Lotus for this throttle
TEST_F(Exige2zz, ThrottleCalibrationStartsFromTheLotusValues) {
	EXPECT_NEAR(0.69f, (engineConfiguration->tpsMin * 5.0f / 1000), 0.01f);
	EXPECT_NEAR(3.87f, (engineConfiguration->tpsMax * 5.0f / 1000), 0.01f);
	EXPECT_NEAR(2.25f, (engineConfiguration->tps1SecondaryMin * 5.0f / 1000), 0.01f);
	EXPECT_NEAR(4.94f, (engineConfiguration->tps1SecondaryMax * 5.0f / 1000), 0.01f);
	EXPECT_TRUE(engineConfiguration->useFordRedundantTps);
}

// A scoop that raises the airbox pressure, hot air: the air mass has to follow
TEST_F(Exige2zzItb, AirFollowsAirboxPressureAndTemperature) {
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
TEST_F(Exige2zzItb, InjectorsHaveMarginEverywhere) {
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
TEST_F(Exige2zzItb, BothRowsTogetherDeliverTheFuelAskedFor) {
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

TEST_F(Exige2zzItb, IdleFuelFollowsManifoldPressure) {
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

TEST_F(Exige2zz, TimingAndMixtureStayCautious) {
	checkTimingAndMixture();
}

TEST_F(Exige2zzItb, TimingAndMixtureStayCautious) {
	checkTimingAndMixture();
}

TEST_F(Exige2zz, ColdAndHotEngineAreLimited) {
	auto limit = [] {
		return interpolate2d(Sensor::getOrZero(SensorType::Clt), config->cltRevLimitRpmBins, config->cltRevLimitRpm);
	};
	EXPECT_TRUE(engineConfiguration->useCltBasedRpmLimit);
	Sensor::setMockValue(SensorType::Clt, 10);
	EXPECT_NEAR(5500, limit(), 1);
	Sensor::setMockValue(SensorType::Clt, 90);
	EXPECT_NEAR(8000, limit(), 1);
	Sensor::setMockValue(SensorType::Clt, 115);
	EXPECT_NEAR(4000, limit(), 1);
	// cold engine: never fast enough to ask for the high lift
	Sensor::setMockValue(SensorType::Clt, 60);
	EXPECT_LT(limit(), engineConfiguration->vvlController.activationRpm);
	// the throttle is closed by the time the cut comes
	EXPECT_LE(engineConfiguration->etbRevLimitStart + engineConfiguration->etbRevLimitRange, engineConfiguration->rpmHardLimit);
}

TEST_F(Exige2zz, HighLiftNeedsSpeedWarmOilAndPressure) {
	auto lifted = [this](float rpm) {
		run(rpm, 100);
		return enginePins.vvlRelay.getLogicValue();
	};
	EXPECT_FALSE(lifted(6100));
	EXPECT_TRUE(lifted(6250));
	// no hunting around the threshold
	EXPECT_TRUE(lifted(6050));
	EXPECT_FALSE(lifted(5950));
	EXPECT_FALSE(lifted(6100));
	// kept up to the rev limiter
	EXPECT_TRUE(lifted(8000));

	Sensor::setMockValue(SensorType::Clt, 60);
	EXPECT_FALSE(lifted(7000));
	Sensor::setMockValue(SensorType::Clt, 90);
	EXPECT_TRUE(lifted(7000));

	Sensor::setMockValue(SensorType::OilPressure, 200);
	EXPECT_FALSE(lifted(7000));
	Sensor::setInvalidMockValue(SensorType::OilPressure);
	EXPECT_FALSE(lifted(7000));
}

// The filling table is made with the cam at rest: it must stay there until the dyno has filled the target table
TEST_F(Exige2zz, IntakeCamStaysAtRestAtFirst) {
	for (const auto& row : config->vvtTable1) {
		for (const auto target : row) {
			EXPECT_EQ(0, target);
		}
	}
}

TEST_F(Exige2zz, ManifoldPressureSensorCurve) {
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
TEST_F(Exige2zz, EveryNameUsedByTheScriptsExists) {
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
