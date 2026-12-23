/**
 * @file exige_k18.cpp
 *
 * Exige project: Rover K-Series 1.8 with the VVC head on fixed cams, four BMW S1000RR throttles, two rows of
 * injectors, E85, on a super-uaEFI board.
 *
 * This is a base tune, for the first start and for the first runs on a dyno. It is not a finished tune.
 * Injection stays off until the timing has been checked with a timing light: see exige/README.md.
 *
 * Where the numbers come from is written next to them:
 * - simulated: the engine simulation of the project, full throttle, 3500 to 8000 rpm
 * - datasheet or measured on the part
 * - estimated: to be replaced by a dyno or by more simulation points
 */

#include "pch.h"

#include "defaults.h"
#include "exige_k18.h"

#ifdef HW_HELLEN_SUPER_UAEFI
#include "hellen_meta.h"
#endif // HW_HELLEN_SUPER_UAEFI

// Alpha-N: every "load" axis of this tune is the throttle opening, in percent. The steps are narrow at the
// bottom, where individual throttles change the airflow the most.
static constexpr uint16_t throttleBins[16] = {0, 2, 4, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50, 65, 80, 100};
static constexpr uint16_t rpmBins[16] = {
	800, 1200, 1600, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000, 7500, 8000};

// Cylinder filling against the airbox pressure and the intake air temperature.
// Last row from 3500 rpm: simulated. Last row below, and every other row: estimated with a filling model of one
// cylinder behind its own throttle. The estimate is within 3 % above 65 % throttle and 10 % above 30 %, but only
// within 35 % on a closed throttle.
static constexpr float fillingTable[16][16] = {
	{26.5f, 19.3f, 14.7f, 11.9f, 9.5f, 8.0f, 6.8f, 6.1f, 5.4f, 4.9f, 4.5f, 4.1f, 3.8f, 3.5f, 3.3f, 3.1f},
	{38.4f, 33.9f, 29.3f, 24.6f, 20.2f, 16.9f, 14.5f, 13.1f, 11.8f, 10.5f, 9.6f, 8.9f, 8.2f, 7.6f, 7.0f, 6.6f},
	{45.5f, 40.7f, 38.2f, 35.5f, 31.3f, 27.8f, 24.2f, 22.2f, 20.1f, 17.8f, 16.4f, 15.2f, 14.0f, 12.9f, 12.1f, 11.2f},
	{51.9f, 45.6f, 42.7f, 41.0f, 38.1f, 36.1f, 33.2f, 32.0f, 29.7f, 26.4f, 24.5f, 23.0f, 21.0f, 19.4f, 18.0f, 16.8f},
	{57.9f, 50.5f, 46.5f, 44.3f, 42.6f, 41.0f, 38.3f, 39.6f, 38.7f, 35.0f, 33.3f, 32.3f, 29.7f, 27.3f, 25.5f, 23.7f},
	{63.2f, 55.6f, 50.9f, 47.9f, 45.4f, 44.0f, 42.4f, 44.5f, 44.1f, 40.9f, 40.3f, 40.1f, 37.7f, 35.1f, 33.3f, 31.4f},
	{68.7f, 61.9f, 57.7f, 53.8f, 50.5f, 47.9f, 46.1f, 49.1f, 49.8f, 47.1f, 47.3f, 47.9f, 45.8f, 44.0f, 42.4f, 40.3f},
	{71.5f, 67.0f, 63.2f, 59.8f, 55.9f, 53.0f, 50.0f, 53.2f, 54.0f, 50.8f, 51.2f, 52.8f, 51.5f, 50.0f, 49.5f, 47.5f},
	{72.8f, 70.8f, 69.6f, 66.6f, 62.9f, 59.4f, 56.1f, 59.8f, 60.1f, 55.8f, 56.5f, 58.2f, 56.1f, 54.2f, 53.7f, 52.5f},
	{73.5f, 72.4f, 74.0f, 73.2f, 70.4f, 67.0f, 63.8f, 68.5f, 69.1f, 63.6f, 64.0f, 65.6f, 62.7f, 60.3f, 59.3f, 57.1f},
	{73.8f, 73.1f, 75.4f, 76.6f, 76.0f, 74.0f, 69.9f, 76.8f, 78.6f, 71.8f, 72.1f, 73.9f, 70.7f, 67.4f, 65.7f, 62.7f},
	{74.0f, 73.8f, 76.6f, 78.3f, 79.8f, 80.6f, 79.2f, 90.6f, 94.2f, 86.1f, 87.4f, 90.5f, 86.3f, 82.4f, 79.7f, 76.3f},
	{74.2f, 74.2f, 77.1f, 79.0f, 80.8f, 82.2f, 81.8f, 96.4f, 103.1f, 95.9f, 99.5f, 104.9f, 100.1f, 95.0f, 92.7f, 88.0f},
	{74.4f, 74.6f, 77.4f, 79.5f, 81.5f, 83.1f, 82.9f, 98.4f, 106.6f, 100.7f, 106.7f, 115.1f, 111.9f, 107.9f, 106.1f, 101.4f},
	{74.7f, 75.3f, 77.7f, 79.8f, 81.8f, 83.4f, 83.3f, 99.2f, 107.6f, 101.9f, 108.4f, 118.0f, 115.8f, 112.8f, 112.1f, 107.9f},
	{75.0f, 76.0f, 78.0f, 80.0f, 82.0f, 83.7f, 83.6f, 99.7f, 108.3f, 102.5f, 109.3f, 119.2f, 117.4f, 114.7f, 114.6f, 111.0f},
};

static void setEngine() {
	strcpy(engineConfiguration->engineMake, "Rover");
	strcpy(engineConfiguration->engineCode, "K18 VVC head");
	strcpy(engineConfiguration->vehicleName, "Exige S1");

	setInline4();
	engineConfiguration->displacement = 1.796f;
	engineConfiguration->compressionRatio = 10.5f;
	// also sets the frequency at which knock is listened to
	engineConfiguration->cylinderBore = 80;

	setCrankOperationMode();
	// The flywheel that the original ECU of the car reads. If the ECU sees teeth but never synchronizes, the engine
	// has the other one: TT_ROVER_K, nothing else to change. See docs/triggers/rover-k-series.md
	engineConfiguration->trigger.type = trigger_type_e::TT_ROVER_K_4_11_5_12;
	engineConfiguration->globalTriggerAngleOffset = 0;
	// Cam target unknown so far. Until it is recognized, ignition stays in wasted spark: the engine runs anyway.
	engineConfiguration->vvtMode[0] = VVT_SINGLE_TOOTH;
	engineConfiguration->isPhaseSyncRequiredForIgnition = false;

	engineConfiguration->injectionMode = IM_SEQUENTIAL;
	engineConfiguration->ignitionMode = IM_INDIVIDUAL_COILS;

	// Spark only, to check the timing with a timing light before the first drop of fuel
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
}

static void setPins() {
#ifdef HW_HELLEN_SUPER_UAEFI
	engineConfiguration->triggerInputPins[0] = Gpio::MM100_IN_D1; // crank, Hall sensor
	engineConfiguration->camInputs[0] = Gpio::MM100_IN_D2; // cam, Hall sensor
	engineConfiguration->camInputs[1] = Gpio::Unassigned;
	engineConfiguration->clutchDownPin = Gpio::MM100_IN_D3; // contact to ground when pressed
	engineConfiguration->clutchDownPinMode = PI_INVERTED_PULLUP;
	engineConfiguration->vehicleSpeedSensorInputPin = Gpio::Unassigned; // comes from CAN
	engineConfiguration->flexSensorPin = Gpio::MM100_IN_VSS;

	engineConfiguration->map.sensor.hwChannel = MM100_IN_MAP1_ANALOG;
	engineConfiguration->lowPressureFuel.hwChannel = MM100_IN_O2S_ANALOG;
	engineConfiguration->oilPressure.hwChannel = MM100_IN_O2S2_ANALOG;
	engineConfiguration->auxLinear1.hwChannel = MM100_IN_CRANK_ANALOG; // gear lever, selection axis
	engineConfiguration->auxLinear2.hwChannel = MM100_IN_CAM_ANALOG; // gear lever, engagement axis

	// Lower row, one per cylinder
	engineConfiguration->injectionPins[0] = Gpio::MM100_INJ1;
	engineConfiguration->injectionPins[1] = Gpio::MM100_INJ2;
	engineConfiguration->injectionPins[2] = Gpio::MM100_INJ3;
	engineConfiguration->injectionPins[3] = Gpio::MM100_INJ4;
	engineConfiguration->injectionPins[4] = Gpio::Unassigned;
	engineConfiguration->injectionPins[5] = Gpio::Unassigned;
	// Upper row, one per cylinder
	engineConfiguration->injectionPinsStage2[0] = Gpio::MM100_INJ5;
	engineConfiguration->injectionPinsStage2[1] = Gpio::MM100_INJ6;
	engineConfiguration->injectionPinsStage2[2] = Gpio::MM100_SPI2_CS; // INJ_7 of the board
	engineConfiguration->injectionPinsStage2[3] = Gpio::MM100_SPI2_SCK; // INJ_8 of the board
	engineConfiguration->ignitionPins[4] = Gpio::Unassigned;
	engineConfiguration->ignitionPins[5] = Gpio::Unassigned;

	// The PDM drives the fans. fuelPumpPin keeps the default of the board: it is the backup wire to the PDM.
	engineConfiguration->fanPin = Gpio::Unassigned;
#endif // HW_HELLEN_SUPER_UAEFI

	engineConfiguration->etbFunctions[0] = DC_Throttle1;
	engineConfiguration->etbFunctions[1] = DC_None;
}

static void setPressureSensor(linear_sensor_s& sensor) {
	// Bosch PST-F 1, 0 to 10 bar
	sensor.v1 = 0.5f;
	sensor.value1 = 0;
	sensor.v2 = 4.5f;
	sensor.value2 = 1000;
}

static void setLeverSensor(linear_sensor_s& sensor) {
	// Position as a share of the travel of the sensor
	sensor.v1 = 0.5f;
	sensor.value1 = 0;
	sensor.v2 = 4.5f;
	sensor.value2 = 100;
}

static void setSensors() {
	// Bosch PSA-N: V = -0.00416 + 4.04162 * bar, 10 to 115 kPa
	// https://www.bosch-motorsport.com/products/sensors/air-pressure/pressure-sensor-air-psa-n/
	setCustomMap(10, 0.400f, 115, 4.644f);

	// Bosch NTC M12, 0 280 130 026: 9397 ohm at -10 C, 2500 at 20, 323 at 80. The bias resistor is the board's.
	auto& clt = engineConfiguration->clt.config;
	clt.tempC_1 = -10;
	clt.resistance_1 = 9397;
	clt.tempC_2 = 20;
	clt.resistance_2 = 2500;
	clt.tempC_3 = 80;
	clt.resistance_3 = 323;

	setPressureSensor(engineConfiguration->lowPressureFuel);
	setPressureSensor(engineConfiguration->oilPressure);
	setLeverSensor(engineConfiguration->auxLinear1);
	setLeverSensor(engineConfiguration->auxLinear2);

	// Throttles and pedal: to be calibrated on the car
}

static void setInjector(injector_s& injector, float flow, const float (&deadTime)[2][8]) {
	static constexpr float volts[8] = {8, 9, 10, 11, 12, 13, 14, 15};
	static constexpr float pressures[2] = {300, 500};

	injector.flow = flow;
	copyArray(injector.battLagCorrBattBins, volts);
	copyArray(injector.battLagCorrPressBins, pressures);
	copyTable(injector.battLagCorrTable, deadTime);
}

// Measured on the injectors of the car, flow at 4 bar
static void setInjectors() {
	static constexpr float lowerDeadTime[2][8] = {
		{1.850f, 1.526f, 1.203f, 1.034f, 0.865f, 0.758f, 0.652f, 0.576f},
		{2.264f, 1.836f, 1.409f, 1.196f, 0.984f, 0.849f, 0.715f, 0.672f},
	};
	static constexpr float upperDeadTime[2][8] = {
		{1.554f, 1.277f, 1.000f, 0.837f, 0.674f, 0.574f, 0.473f, 0.403f},
		{1.957f, 1.591f, 1.224f, 1.032f, 0.840f, 0.716f, 0.593f, 0.506f},
	};
	setInjector(engineConfiguration->injector, 294, lowerDeadTime); // Bosch 0 280 158 037
	setInjector(engineConfiguration->injectorSecondary, 390, upperDeadTime); // Bosch 0 280 158 038

	// Below 1 ms the lower row delivers less than its flow says
	engineConfiguration->injectorNonlinearMode = INJ_PolynomialAdder;
	engineConfiguration->applyNonlinearBelowPulse = 1;
	setArrayValues(engineConfiguration->injectorCorrectionPolynomial, 0);
	engineConfiguration->injectorCorrectionPolynomial[0] = 0.4226f;
	engineConfiguration->injectorCorrectionPolynomial[1] = -0.9379f;
	engineConfiguration->injectorCorrectionPolynomial[2] = 0.6771f;
	engineConfiguration->injectorCorrectionPolynomial[3] = -0.1575f;

	// Returnless rail, regulated by the speed of the pump, with its own pressure sensor
	engineConfiguration->fuelReferencePressure = 400;
	engineConfiguration->secondaryInjectorFuelReferencePressure = 400;
	engineConfiguration->injectorCompensationMode = ICM_SensedRailPressure;
	engineConfiguration->secondaryInjectorCompensationMode = ICM_SensedRailPressure;
	engineConfiguration->injectorPressureType = IPT_Low;
	engineConfiguration->fuelPressureSensorMode = FPM_Gauge;

	// Share of the fuel that the upper row delivers. None at small load, where its pulses would be too short to be
	// accurate, then straight to a real share. At full power both rows are open for about the same time.
	static constexpr uint16_t loadBins[6] = {0, 20, 30, 50, 80, 100};
	static constexpr uint16_t stagingRpmBins[6] = {0, 4000, 4500, 5500, 6500, 8000};
	static constexpr uint8_t staging[6][6] = {
		{0, 0, 0, 0, 0, 0},
		{0, 0, 0, 0, 0, 0},
		{0, 0, 0, 21, 30, 35},
		{0, 0, 20, 45, 50, 50},
		{0, 0, 35, 57, 57, 57},
		{0, 0, 35, 57, 57, 57},
	};
	engineConfiguration->enableStagedInjection = true;
	copyArray(config->injectorStagingLoadBins, loadBins);
	copyArray(config->injectorStagingRpmBins, stagingRpmBins);
	copyTable(config->injectorStagingTable, staging);

	// The engine runs lean when a row stays open all the time: cut before that
	engineConfiguration->maxInjectorDutyInstant = 95;
	engineConfiguration->maxInjectorDutySustained = 85;
	engineConfiguration->maxInjectorDutySustainedTimeout = 0.5f;
}

static void setFuelPump() {
	// The ECU regulates the pressure, the PDM drives the pump with the duty that it receives
	engineConfiguration->fuelPumpMode = fuel_pump_mode_e::Pwm;
	engineConfiguration->fuelPumpPwmFrequency = 100;
	engineConfiguration->fuelPumpMinDuty = 25;
	engineConfiguration->fuelPumpMaxDuty = 100;
	setTable(config->fuelPressureTargetTable, 400);
	// estimated, to be measured with the pump of the car
	setTable(config->fuelPumpBaseDutyTable, 60);
}

static void setAir() {
	setAlgorithm(engine_load_mode_e::LM_ALPHA_N);
	engineConfiguration->alphaNUseAirboxPressure = true;
	engineConfiguration->alphaNUseIat = true;
	copyArray(config->veLoadBins, throttleBins);
	copyArray(config->veRpmBins, rpmBins);
	copyTable(config->veTable, fillingTable);

	// Throttle sensor lost: manifold pressure takes over, with a limited engine speed
	engineConfiguration->alphaNMapFallbackVe = 85;
	engineConfiguration->alphaNMapFallbackRpmLimit = 3000;

	// Idle: a throttle moved by a tenth of a degree changes the airflow a lot, manifold pressure is a better witness.
	// This table is multiplied by the airbox pressure too, so it holds: filling at that manifold pressure times
	// manifold pressure over atmospheric pressure. Estimated.
	static constexpr uint8_t idleMapBins[4] = {30, 45, 60, 80};
	static constexpr uint16_t idleRpmBins[4] = {800, 1100, 1400, 1800};
	static constexpr float idleFilling[4] = {13.6f, 20.9f, 29.0f, 42.0f};
	engineConfiguration->useSeparateVeForIdle = true;
	engineConfiguration->idleVeOverrideMode = VE_MAP;
	copyArray(config->idleVeLoadBins, idleMapBins);
	copyArray(config->idleVeRpmBins, idleRpmBins);
	for (size_t load = 0; load < efi::size(idleFilling); load++) {
		setArrayValues(config->idleVeTable[load], idleFilling[load]);
	}
}

static void setFuel() {
	// Pure gasoline and pure ethanol, the flex sensor blends them
	engineConfiguration->stoichRatioPrimary = 14.7f;
	engineConfiguration->stoichRatioSecondary = 9.0f;
	engineConfiguration->flexFallbackEthanol = 85;

	// Rich where the cylinders are full, close to stoichiometric elsewhere. Estimated, cautious.
	copyArray(config->lambdaLoadBins, throttleBins);
	copyArray(config->lambdaRpmBins, rpmBins);
	for (size_t load = 0; load < efi::size(throttleBins); load++) {
		for (size_t rpm = 0; rpm < efi::size(rpmBins); rpm++) {
			const float fill = fillingTable[load][rpm] / fillingTable[efi::size(throttleBins) - 1][rpm];
			config->lambdaTable[load][rpm] = interpolateClamped(0.70f, 0.95f, 0.95f, 0.85f, fill);
		}
	}

	// No learning and no correction on top of a base tune: the errors must stay visible
	engineConfiguration->fuelClosedLoopCorrectionEnabled = false;

	// Ethanol hardly evaporates when cold: more fuel to start, and more again on a cold engine. Estimated.
	static constexpr float warmFactor[CRANKING_FLEX_SIZE] = {1.0f, 1.2f, 1.4f, 1.65f};
	static constexpr float coldFactor[CRANKING_FLEX_SIZE] = {1.0f, 1.2f, 1.7f, 2.3f};
	static constexpr uint8_t ethanolBins[CRANKING_FLEX_SIZE] = {0, 35, 65, 100};
	static_assert(CRANKING_FLEX_SIZE == PRIME_FLEX_SIZE);
	engineConfiguration->flexCranking = true;
	copyArray(config->crankingFuelFlexBins, ethanolBins);
	copyArray(engineConfiguration->primeFlexBins, ethanolBins);
	for (size_t ethanol = 0; ethanol < efi::size(ethanolBins); ethanol++) {
		for (size_t i = 0; i < CRANKING_CURVE_SIZE; i++) {
			const float factor = interpolateClamped(
				0, coldFactor[ethanol], 40, warmFactor[ethanol], config->crankingFuelBins[i]);
			// the format of the table stops at 5.1
			config->crankingFuelFlexTable[ethanol][i] = minF(5, config->crankingFuelCoef[i] * factor);
		}
		for (size_t i = 0; i < PRIME_CURVE_COUNT; i++) {
			const float factor = interpolateClamped(
				0, coldFactor[ethanol], 40, warmFactor[ethanol], engineConfiguration->primeBins[i]);
			// the format of the table stops at 1275 mg
			engineConfiguration->primeFlexTable[ethanol][i] = minF(1275, engineConfiguration->primeValues[i] * factor);
		}
	}
}

static void setIgnition() {
	// Gasoline values: ethanol only allows more, and the ECU loses that part when the flex sensor fails.
	// Full throttle row, then up to 12 degrees more where the cylinders are poorly filled. Estimated, cautious.
	static constexpr float fullThrottle[16] = {8, 10, 12, 14, 16, 18, 19, 19, 19, 20, 21, 21, 22, 23, 24, 24};
	copyArray(config->ignitionLoadBins, throttleBins);
	copyArray(config->ignitionRpmBins, rpmBins);
	for (size_t load = 0; load < efi::size(throttleBins); load++) {
		for (size_t rpm = 0; rpm < efi::size(rpmBins); rpm++) {
			const float fill = fillingTable[load][rpm] / fillingTable[efi::size(throttleBins) - 1][rpm];
			config->ignitionTable[load][rpm] = fullThrottle[rpm] + interpolateClamped(0.4f, 12, 1, 0, fill);
		}
	}

	// VAG coils with a built-in driver. Published for other part numbers of the family: check the current of these.
	setArrayValues(config->sparkDwellValues, 2.4f);
	engineConfiguration->ignitionDwellForCrankingMs = 4;

	engineConfiguration->useSeparateAdvanceForIdle = true;
	setArrayValues(config->idleAdvance, 12);
	engineConfiguration->useIdleTimingPidControl = true;
}

static void setIdle() {
	static constexpr float warmupBins[CLT_CURVE_SIZE] = {
		-40, -30, -20, -10, 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110};
	copyArray(config->cltIdleRpmBins, warmupBins);
	for (size_t i = 0; i < CLT_CURVE_SIZE; i++) {
		config->cltIdleRpm[i] = interpolateClamped(20, 1300, 80, 950, warmupBins[i]);
	}

	// Throttle opening at idle, in percent of etbIdleThrottleRange. Fixed by coolant temperature to begin with, the
	// speed loop comes once the engine idles by itself. Estimated.
	engineConfiguration->idleMode = idle_mode_e::IM_MANUAL;
	engineConfiguration->etbIdleThrottleRange = 15;
	setLinearCurve(config->cltIdleCorrBins, -20, 85, 1);
	for (auto& row : config->cltIdleCorrTable) {
		for (size_t i = 0; i < efi::size(row); i++) {
			row[i] = interpolateClamped(0, 20, 80, 5, config->cltIdleCorrBins[i]);
		}
	}
	setArrayValues(config->cltCrankingCorr, 30);
}

static void setLimits() {
	// Speed that the original valve train is given for, https://manualmachine.com/rover/k18vvc/20451934-workbook
	// Raise it only with springs, bolts and an oil sump made for more.
	engineConfiguration->rpmHardLimit = 7300;
	engineConfiguration->rpmHardLimitHyst = 100;
	// Cold oil, then hot coolant
	static constexpr int16_t limitTemperature[CLT_LIMITER_CURVE_SIZE] = {10, 70, 108, 115};
	static constexpr uint16_t limitRpm[CLT_LIMITER_CURVE_SIZE] = {4500, 7300, 7300, 4000};
	engineConfiguration->useCltBasedRpmLimit = true;
	copyArray(config->cltRevLimitRpmBins, limitTemperature);
	copyArray(config->cltRevLimitRpm, limitRpm);
	// The throttle closes first, the cut is the last resort
	engineConfiguration->etbRevLimitStart = 7050;
	engineConfiguration->etbRevLimitRange = 250;
	engineConfiguration->limpRpmLimit = 4500;

	engineConfiguration->etbJamTimeout = 0.5f;
	engineConfiguration->etbJamDetectThreshold = 10;

	// Leaner than the target by this much under load: something is wrong with the fuel, cut
	engineConfiguration->lambdaProtectionEnable = true;
	engineConfiguration->lambdaProtectionMinLoad = 40;
	engineConfiguration->lambdaProtectionMinTps = 40;
	engineConfiguration->lambdaProtectionMinRpm = 3000;
	engineConfiguration->lambdaProtectionTimeout = 0.5f;
	engineConfiguration->lambdaProtectionRestoreLoad = 20;
	engineConfiguration->lambdaProtectionRestoreTps = 15;
	engineConfiguration->lambdaProtectionRestoreRpm = 2500;
	setLinearCurve(config->lambdaMaxDeviationLoadBins, 40, 100, 1);
	setLinearCurve(config->lambdaMaxDeviationRpmBins, 3000, 7500, 1);
	setTable(config->lambdaMaxDeviationTable, 0.08f);

	// Rover gives 375 kPa at 2500 rpm hot, 100 kPa at idle and a relief valve at 410 kPa:
	// https://workshop-manuals.com/landrover/freelander-b/general_data/engine_k1.8_petrol/page_78/
	static constexpr uint16_t oilRpm[8] = {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000};
	static constexpr float oilPressure[8] = {50, 120, 200, 250, 280, 280, 280, 280};
	engineConfiguration->minOilPressureAfterStart = 50;
	engineConfiguration->enableOilPressureProtect = true;
	engineConfiguration->minimumOilPressureTimeout = 0.5f;
	copyArray(config->minimumOilPressureBins, oilRpm);
	copyArray(config->minimumOilPressureValues, oilPressure);

	// Knock: only the cylinder that knocks loses timing. Noise levels are to be measured on the engine.
	engineConfiguration->knockRetardPerCylinder = true;
	engineConfiguration->knockRetardAggression = 20;
	engineConfiguration->knockSensorLostRetard = 3;
	setTable(config->maxKnockRetardTable, 2);
}

// Values read by the scripts of exige/lua and by exige_pdm.cpp, found by name
static void setScriptData() {
	// Share of the maximum torque, for the traction control of the ABS module. Estimated from the filling.
	static constexpr int16_t torqueThrottle[SCRIPT_TABLE_8] = {0, 5, 10, 16, 25, 40, 65, 100};
	static constexpr int16_t torqueRpm[SCRIPT_TABLE_8] = {800, 2000, 3000, 4000, 5000, 6000, 7000, 8000};
	static constexpr float torque[SCRIPT_TABLE_8][SCRIPT_TABLE_8] = {
		{20, 3, 0, 0, 0, 0, 0, 0},
		{44, 30, 21, 12, 3, 0, 0, 0},
		{59, 40, 34, 30, 24, 17, 7, 0},
		{68, 53, 43, 39, 34, 30, 23, 13},
		{70, 67, 58, 55, 48, 44, 34, 24},
		{70, 72, 72, 78, 72, 70, 57, 44},
		{71, 74, 75, 86, 88, 96, 84, 70},
		{71, 74, 75, 87, 90, 100, 92, 80},
	};
	strcpy(config->scriptTableName[0], "TorquePct");
	copyArray(config->scriptTable1LoadBins, torqueThrottle);
	copyArray(config->scriptTable1RpmBins, torqueRpm);
	copyTable(config->scriptTable1, torque);

	static constexpr float fanBins[SCRIPT_CURVE_8] = {70, 85, 90, 94, 98, 102, 110, 120};
	static constexpr float fanDuty[SCRIPT_CURVE_8] = {0, 0, 30, 60, 100, 100, 100, 100};
	static constexpr float fan2Duty[SCRIPT_CURVE_8] = {0, 0, 0, 0, 50, 100, 100, 100};
	static constexpr float waterPumpBins[SCRIPT_CURVE_8] = {0, 40, 60, 75, 85, 92, 98, 110};
	static constexpr float waterPumpDuty[SCRIPT_CURVE_8] = {20, 20, 30, 45, 65, 85, 100, 100};
	// PG1 five-speed, by gear
	static constexpr float gears[SCRIPT_CURVE_8] = {1, 2, 3, 4, 5, 6, 7, 8};
	static constexpr float ratios[SCRIPT_CURVE_8] = {3.17f, 1.84f, 1.31f, 1.03f, 0.77f, 0.77f, 0.77f, 0.77f};
	strcpy(config->scriptCurveName[2], "FanDuty");
	copyArray(config->scriptCurve3Bins, fanBins);
	copyArray(config->scriptCurve3, fanDuty);
	strcpy(config->scriptCurveName[3], "Fan2Duty");
	copyArray(config->scriptCurve4Bins, fanBins);
	copyArray(config->scriptCurve4, fan2Duty);
	strcpy(config->scriptCurveName[4], "WaterPumpDuty");
	copyArray(config->scriptCurve5Bins, waterPumpBins);
	copyArray(config->scriptCurve5, waterPumpDuty);
	strcpy(config->scriptCurveName[5], "GearRatio");
	copyArray(config->scriptCurve6Bins, gears);
	copyArray(config->scriptCurve6, ratios);

	static constexpr struct {
		const char* name;
		float value;
	} settings[SCRIPT_SETTING_COUNT] = {
		{"LeverSelLow", 33},
		{"LeverSelHigh", 67},
		{"LeverEngFwd", 70},
		{"LeverEngBack", 30},
		{"BlipGain", 1},
		{"BlipMax", 30},
		{"BlipTicks", 50},
		{"ShiftCutPedal", 80},
	};
	for (size_t i = 0; i < efi::size(settings); i++) {
		strcpy(config->scriptSettingName[i], settings[i].name);
		engineConfiguration->scriptSetting[i] = settings[i].value;
	}
}

static void setShiftCut() {
	// The lever script asks for the cut, this only bounds it
	engineConfiguration->torqueReductionEnabled = true;
	engineConfiguration->torqueReductionActivationMode = TORQUE_REDUCTION_BUTTON;
	engineConfiguration->torqueReductionTriggerPin = Gpio::Unassigned;
	engineConfiguration->limitTorqueReductionTime = true;
	engineConfiguration->torqueReductionArmingRpm = 2500;
	engineConfiguration->torqueReductionArmingApp = 50;

	config->torqueReductionCutXaxis = GPPWM_Rpm;
	config->torqueReductionTimeXaxis = GPPWM_Rpm;
	setLinearCurve(config->torqueReductionCutXBins, 2000, 7000, 1);
	setLinearCurve(config->torqueReductionTimeXBins, 2000, 7000, 1);
	setTable(config->torqueReductionIgnitionCutTable, 100);
	setTable(config->torqueReductionTimeTable, 500);
}

void setExigeK18() {
	setEngine();
	setPins();
	setSensors();
	setAir();
	setFuel();
	setInjectors();
	setFuelPump();
	setIgnition();
	setIdle();
	setLimits();
	setShiftCut();
	setScriptData();

	// The bus of the car, see exige/can/exige.dbc
	engineConfiguration->canBaudRate = B1MBPS;
	engineConfiguration->canSleepPeriodMs = 20;
	engineConfiguration->exigePdmCanEnabled = true;
}
