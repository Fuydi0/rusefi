/**
 * @file exige_2zz.cpp
 *
 * Exige project: Toyota 2ZZ-GE (1.8, variable intake cam timing and two-stage cam lift), E85, on a super-uaEFI board.
 *
 * Two intakes, one base tune for each:
 * - setExige2zz: original electronic throttle (Lotus, model year 2006 on) and original injectors
 * - setExige2zzItb: four BMW S1000RR throttles and two rows of injectors
 *
 * This is a base tune, for the first start and for the first runs on a dyno. It is not a finished tune.
 * Injection stays off until the timing has been checked with a timing light: see exige/README.md.
 *
 * Where the numbers come from is written next to them:
 * - published: SAE paper 2000-01-0671 (torque curve of the original engine), Lotus and Toyota workshop manuals
 * - datasheet or measured on the part
 * - estimated: to be replaced by a dyno or by a simulation of this engine
 */

#include "pch.h"

#include "defaults.h"
#include "exige_2zz.h"

#ifdef HW_HELLEN_SUPER_UAEFI
#include "hellen_meta.h"
#endif // HW_HELLEN_SUPER_UAEFI

// Throttle opening, in percent. The steps are narrow at the bottom, where the airflow changes the most.
static constexpr uint16_t throttleBins[16] = {0, 2, 4, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50, 65, 80, 100};
static constexpr uint16_t rpmBins[16] = {
	800, 1200, 1600, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5400, 5800, 6100, 6600, 7300, 8000};

// Engine speed where the oil valve switches the cams to their high lift, and where it lets them back down.
// Same values as Lotus: https://www.primauto.net/LotusServiceManualEliseS2/nuovi2017/Elise-1zz-2zz-1zr-Exige-211-Service-Manual.pdf
// The steps of rpmBins are narrow around it: the filling changes there from one cam to the other.
static constexpr uint16_t liftRpm = 6200;
static constexpr uint16_t liftRpmWindow = 200;

// Original intake. Full throttle filling, from the published torque curve of the engine.
static constexpr float fullThrottleFilling[16] = {
	60.3f, 65.5f, 70.7f, 76.3f, 78.5f, 79.9f, 84.5f, 90.8f, 91.4f, 92.2f, 91.6f, 91.9f, 100.6f, 106.3f, 109.5f, 106.6f};
// Original intake. Speed density: every "load" axis is the manifold pressure, in kPa.
static constexpr uint16_t manifoldBins[16] = {20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 90, 100, 105};

// Individual throttles. Alpha-N: every "load" axis is throttleBins.
// Cylinder filling against the airbox pressure and the intake air temperature.
// Last row: from the published torque curve of the original engine, plus up to 8 % at high speed for the individual
// throttles. That gain is estimated. Every other row: share of the full throttle filling that the same throttles let
// through for the same airflow, from a filling model of one cylinder behind its own throttle.
// Above liftRpm the table only holds with the cams on their high lift.
static constexpr float itbFillingTable[16][16] = {
	{24.4f, 19.3f, 14.9f, 12.0f, 9.6f, 8.0f, 6.8f, 6.2f, 5.5f, 4.9f, 4.5f, 4.3f, 4.1f, 3.7f, 3.4f, 3.1f},
	{34.1f, 31.0f, 28.3f, 24.6f, 20.3f, 17.0f, 14.6f, 13.2f, 11.8f, 10.6f, 9.7f, 9.1f, 8.7f, 8.1f, 7.2f, 6.7f},
	{39.6f, 37.0f, 35.8f, 34.6f, 30.9f, 27.5f, 24.4f, 22.3f, 20.0f, 18.1f, 16.5f, 15.5f, 14.9f, 13.8f, 12.4f, 11.3f},
	{44.4f, 41.7f, 40.0f, 39.7f, 37.2f, 35.1f, 33.5f, 31.6f, 28.9f, 26.7f, 24.5f, 23.1f, 22.4f, 20.8f, 18.5f, 17.0f},
	{48.7f, 46.4f, 43.8f, 43.0f, 41.3f, 39.7f, 38.8f, 38.2f, 36.2f, 34.5f, 32.4f, 31.0f, 30.8f, 29.3f, 26.2f, 24.0f},
	{52.4f, 50.9f, 48.1f, 46.6f, 44.2f, 42.6f, 42.9f, 42.8f, 40.9f, 39.2f, 37.9f, 36.8f, 37.6f, 36.8f, 34.1f, 31.8f},
	{56.2f, 56.0f, 54.1f, 52.4f, 49.2f, 46.6f, 46.7f, 47.0f, 45.3f, 44.2f, 43.6f, 42.8f, 44.4f, 44.4f, 43.3f, 40.8f},
	{58.0f, 59.6f, 59.0f, 58.1f, 54.5f, 51.6f, 50.7f, 50.9f, 49.1f, 47.9f, 47.1f, 46.2f, 48.4f, 49.4f, 50.2f, 48.1f},
	{58.9f, 62.1f, 64.1f, 64.5f, 61.2f, 57.8f, 56.9f, 57.2f, 55.1f, 53.4f, 51.7f, 50.9f, 53.4f, 54.1f, 54.4f, 53.1f},
	{59.3f, 63.1f, 67.2f, 70.4f, 68.3f, 65.1f, 64.7f, 65.4f, 63.1f, 61.3f, 58.9f, 57.8f, 60.4f, 60.8f, 60.2f, 57.8f},
	{59.5f, 63.6f, 68.2f, 73.3f, 73.2f, 71.5f, 70.9f, 72.8f, 71.0f, 69.6f, 66.5f, 65.2f, 68.0f, 68.5f, 66.8f, 63.4f},
	{59.7f, 64.0f, 69.2f, 74.8f, 76.5f, 77.1f, 80.5f, 84.9f, 84.1f, 83.3f, 79.8f, 78.6f, 82.7f, 83.7f, 81.2f, 77.2f},
	{59.8f, 64.3f, 69.6f, 75.5f, 77.4f, 78.5f, 83.3f, 89.5f, 90.1f, 90.8f, 88.9f, 88.5f, 94.8f, 97.1f, 94.3f, 89.0f},
	{59.9f, 64.6f, 69.9f, 75.9f, 78.0f, 79.3f, 84.5f, 91.2f, 92.3f, 93.7f, 93.3f, 93.8f, 102.5f, 107.5f, 107.7f, 102.6f},
	{60.1f, 65.0f, 70.3f, 76.2f, 78.3f, 79.6f, 84.9f, 91.9f, 93.1f, 94.6f, 94.4f, 95.1f, 104.5f, 110.8f, 113.5f, 109.2f},
	{60.3f, 65.5f, 70.7f, 76.4f, 78.5f, 79.9f, 85.2f, 92.3f, 93.6f, 95.2f, 95.0f, 95.8f, 105.4f, 112.1f, 115.9f, 112.3f},
};

static void setEngine() {
	strcpy(engineConfiguration->engineMake, "Toyota");
	strcpy(engineConfiguration->engineCode, "2ZZ-GE");
	strcpy(engineConfiguration->vehicleName, "Exige S1");

	setInline4();
	engineConfiguration->displacement = 1.796f;
	engineConfiguration->compressionRatio = 11.5f;
	// also sets the frequency at which knock is listened to
	engineConfiguration->cylinderBore = 82;

	setCrankOperationMode();
	// Crank wheel of the engine: 36 teeth minus 2. The first tooth after the gap comes 225 degrees before the top dead
	// center of cylinders 1 and 4 according to Lotus. To be confirmed with a timing light.
	engineConfiguration->trigger.type = trigger_type_e::TT_TOOTHED_WHEEL_36_2;
	engineConfiguration->globalTriggerAngleOffset = 225;
	// Three teeth on the intake cam, at the places of a wheel of four with one missing. The offset is the one of the
	// 1NZ-FE, a cousin of this engine: to be set so that the cam reads 0 degrees at rest.
	engineConfiguration->vvtMode[0] = VVT_TOYOTA_4_1;
	engineConfiguration->vvtOffsets[0] = 316;
	// Until the cam is recognized, ignition stays in wasted spark: the engine runs anyway.
	engineConfiguration->isPhaseSyncRequiredForIgnition = false;

	engineConfiguration->injectionMode = IM_SEQUENTIAL;
	engineConfiguration->ignitionMode = IM_INDIVIDUAL_COILS;

	// Spark only, to check the timing with a timing light before the first drop of fuel
	engineConfiguration->isIgnitionEnabled = true;
	engineConfiguration->isInjectionEnabled = false;
}

static void setPins() {
#ifdef HW_HELLEN_SUPER_UAEFI
	engineConfiguration->triggerInputPins[0] = Gpio::MM100_UART8_TX; // crank, original coil sensor
	engineConfiguration->camInputs[0] = Gpio::MM100_UART8_RX; // intake cam, original coil sensor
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

	// One per cylinder, under the throttle
	engineConfiguration->injectionPins[0] = Gpio::MM100_INJ1;
	engineConfiguration->injectionPins[1] = Gpio::MM100_INJ2;
	engineConfiguration->injectionPins[2] = Gpio::MM100_INJ3;
	engineConfiguration->injectionPins[3] = Gpio::MM100_INJ4;
	engineConfiguration->injectionPins[4] = Gpio::Unassigned;
	engineConfiguration->injectionPins[5] = Gpio::Unassigned;
	engineConfiguration->ignitionPins[4] = Gpio::Unassigned;
	engineConfiguration->ignitionPins[5] = Gpio::Unassigned;

	// The PDM drives the fans. fuelPumpPin keeps the default of the board: it is the backup wire to the PDM.
	engineConfiguration->fanPin = Gpio::Unassigned;

	// The two oil valves of the head
	engineConfiguration->vvtPins[0] = Gpio::MM100_IGN8; // cam timing, to ground, pulsed
	engineConfiguration->vvtPins[1] = Gpio::Unassigned; // the exhaust cam is fixed
	engineConfiguration->vvlRelayPin = Gpio::MM100_LED2_GREEN; // cam lift, 12 V, on or off
	engineConfiguration->vvlRelayPinMode = OM_DEFAULT;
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
	// The original Toyota sensor follows the same curve: 2320 to 2590 ohm at 20 C, 310 to 326 at 80.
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

	// Pedal and individual throttles: to be calibrated on the car
}

// Electronic throttle of the 2ZZ-GE in the Lotus from model year 2006 on
static void setOriginalThrottle() {
	// First track 0.69 V closed, 3.87 V open. Second track 2.25 V, and 4.94 V where it stops rising, before the throttle
	// is fully open. Lotus: +-5 %, so these only get the calibration started.
	// https://www.primauto.net/LotusServiceManualEliseS2/Service%20note%20codici%20EOBD%20Lotus%20toyota.pdf
	setTPS1Calibration(
		convertVoltageTo10bitADC(0.69f), convertVoltageTo10bitADC(3.87f),
		convertVoltageTo10bitADC(2.25f), convertVoltageTo10bitADC(4.94f));
	engineConfiguration->useFordRedundantTps = true;
	// Opening where the second track stops rising. Usual value for a Toyota throttle: to be measured on this one.
	engineConfiguration->tpsSecondaryMaximum = 65;
}

static void setInjector(injector_s& injector, float flow, const float (&deadTime)[2][8]) {
	static constexpr float volts[8] = {8, 9, 10, 11, 12, 13, 14, 15};
	static constexpr float pressures[2] = {300, 500};

	injector.flow = flow;
	copyArray(injector.battLagCorrBattBins, volts);
	copyArray(injector.battLagCorrPressBins, pressures);
	copyTable(injector.battLagCorrTable, deadTime);
}

static void setFuelRail() {
	// Returnless rail, regulated by the speed of the pump, with its own pressure sensor
	engineConfiguration->injectorCompensationMode = ICM_SensedRailPressure;
	engineConfiguration->injectorPressureType = IPT_Low;
	engineConfiguration->fuelPressureSensorMode = FPM_Gauge;

	// The engine runs lean when a row stays open all the time: cut before that
	engineConfiguration->maxInjectorDutyInstant = 95;
	engineConfiguration->maxInjectorDutySustained = 85;
	engineConfiguration->maxInjectorDutySustainedTimeout = 0.5f;
}

static void setOriginalInjectors() {
	// Usual figure for this injector, 310 cc/min, taken at the 3 bar of the original rail:
	// https://support.haltech.com/portal/en/kb/articles/2zz-ge-engine
	engineConfiguration->fuelReferencePressure = 300;
	// Two tuners found 0.93 ms at 14 V, the slope comes from an Apexi base map for the same injector:
	// https://www.hpacademy.com/forum/general-tuning-discussion/show/looking-for-2zz-yellow-310cc-injectors-dead-time
	// The effect of the pressure is not known. To be measured on a bench, like the flow.
	static constexpr float deadTime[2][8] = {
		{2.15f, 1.87f, 1.59f, 1.40f, 1.21f, 1.07f, 0.93f, 0.82f},
		{2.15f, 1.87f, 1.59f, 1.40f, 1.21f, 1.07f, 0.93f, 0.82f},
	};
	setInjector(engineConfiguration->injector, 310, deadTime);
	engineConfiguration->injectorNonlinearMode = INJ_None;
	engineConfiguration->enableStagedInjection = false;
}

// Measured on the injectors of the car, flow at 4 bar
static void setTwoRowsOfInjectors() {
#ifdef HW_HELLEN_SUPER_UAEFI
	// Upper row, one per cylinder
	engineConfiguration->injectionPinsStage2[0] = Gpio::MM100_INJ5;
	engineConfiguration->injectionPinsStage2[1] = Gpio::MM100_INJ6;
	engineConfiguration->injectionPinsStage2[2] = Gpio::MM100_SPI2_CS; // INJ_7 of the board
	engineConfiguration->injectionPinsStage2[3] = Gpio::MM100_SPI2_SCK; // INJ_8 of the board
#endif // HW_HELLEN_SUPER_UAEFI

	engineConfiguration->fuelReferencePressure = 400;
	engineConfiguration->secondaryInjectorFuelReferencePressure = 400;
	engineConfiguration->secondaryInjectorCompensationMode = ICM_SensedRailPressure;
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

// Filling at a given manifold pressure, as a share of the filling at full throttle: the burnt gas left in the cylinder
// takes more room when the manifold pressure is low. Usual formula for an ideal cycle, see Heywood, "Internal
// Combustion Engine Fundamentals", chapter 6.
static float getPressureShare(float manifoldPressure) {
	constexpr float compression = 11.5f;
	constexpr float gamma = 1.35f;
	return (gamma - 1) / gamma + (compression - STD_ATMOSPHERE / manifoldPressure) / (gamma * (compression - 1));
}

// Value number `index` when `points` are spread evenly over `size` cells, the first and the last ones included
template <size_t N> static float spread(const float (&points)[N], size_t index, size_t size) {
	const float position = static_cast<float>(index) * (N - 1) / (size - 1);
	const size_t low = minI(static_cast<int>(position), N - 2);
	return points[low] + (points[low + 1] - points[low]) * (position - low);
}

static void setPlenumAir() {
	setAlgorithm(engine_load_mode_e::LM_SPEED_DENSITY);
	copyArray(config->veLoadBins, manifoldBins);
	copyArray(config->veRpmBins, rpmBins);
	for (size_t load = 0; load < efi::size(manifoldBins); load++) {
		const float share = getPressureShare(manifoldBins[load]);
		for (size_t rpm = 0; rpm < efi::size(rpmBins); rpm++) {
			config->veTable[load][rpm] = fullThrottleFilling[rpm] * share;
		}
	}
	engineConfiguration->useSeparateVeForIdle = false;

	// The filling is given against the intake air temperature: what the air gains on the hot walls is already in it
	engineConfiguration->tChargeMode = TCHARGE_MODE_RPM_TPS;
	engineConfiguration->tChargeMinRpmMinTps = 1;
	engineConfiguration->tChargeMinRpmMaxTps = 1;
	engineConfiguration->tChargeMaxRpmMinTps = 1;
	engineConfiguration->tChargeMaxRpmMaxTps = 1;

	// Manifold pressure sensor lost: pressure guessed from the throttle. Airflow of a 60 mm throttle, estimated.
	static constexpr float openings[6] = {0, 8, 16, 25, 45, 100};
	static constexpr float speeds[6] = {800, 2000, 3500, 5000, 6500, 8000};
	static constexpr float pressure[6][6] = {
		{15, 9, 9, 9, 9, 9},
		{89, 45, 26, 19, 15, 14},
		{99, 84, 58, 39, 29, 24},
		{101, 96, 84, 68, 50, 42},
		{101, 100, 98, 94, 87, 81},
		{101, 101, 101, 101, 100, 99},
	};
	// The size of the table in the ECU depends on the board: spread these points over it
	for (size_t load = 0; load < efi::size(config->mapEstimateTpsBins); load++) {
		config->mapEstimateTpsBins[load] = spread(openings, load, efi::size(config->mapEstimateTpsBins));
	}
	for (size_t rpm = 0; rpm < efi::size(config->mapEstimateRpmBins); rpm++) {
		config->mapEstimateRpmBins[rpm] = static_cast<uint16_t>(spread(speeds, rpm, efi::size(config->mapEstimateRpmBins)));
	}
	for (size_t load = 0; load < efi::size(config->mapEstimateTpsBins); load++) {
		for (size_t rpm = 0; rpm < efi::size(config->mapEstimateRpmBins); rpm++) {
			float column[6];
			for (size_t i = 0; i < efi::size(column); i++) {
				column[i] = spread(pressure[i], rpm, efi::size(config->mapEstimateRpmBins));
			}
			config->mapEstimateTable[load][rpm] = spread(column, load, efi::size(config->mapEstimateTpsBins));
		}
	}
}

static void setItbAir() {
	setAlgorithm(engine_load_mode_e::LM_ALPHA_N);
	engineConfiguration->alphaNUseAirboxPressure = true;
	engineConfiguration->alphaNUseIat = true;
	copyArray(config->veLoadBins, throttleBins);
	copyArray(config->veRpmBins, rpmBins);
	copyTable(config->veTable, itbFillingTable);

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

// Filling of the cylinders, as a share of what they take at full throttle at the same speed
static float getPlenumFill(size_t load, size_t /*rpm*/) {
	return manifoldBins[load] / 100.0f;
}

static float getItbFill(size_t load, size_t rpm) {
	return itbFillingTable[load][rpm] / itbFillingTable[efi::size(throttleBins) - 1][rpm];
}

static void setMixtureAndAdvance(const uint16_t (&loadBins)[16], float (*getFill)(size_t load, size_t rpm)) {
	copyArray(config->lambdaLoadBins, loadBins);
	copyArray(config->lambdaRpmBins, rpmBins);
	copyArray(config->ignitionLoadBins, loadBins);
	copyArray(config->ignitionRpmBins, rpmBins);

	// Advance: gasoline values. Ethanol only allows more, and the ECU loses that part when the flex sensor fails.
	// Full throttle row, then up to 12 degrees more where the cylinders are poorly filled. Estimated, cautious.
	// Lower than on an engine with less compression, and flat where the high lift fills the cylinders better.
	static constexpr float fullThrottle[16] = {6, 8, 10, 12, 14, 15, 16, 16, 16, 17, 18, 18, 18, 18, 20, 21};
	for (size_t load = 0; load < efi::size(loadBins); load++) {
		for (size_t rpm = 0; rpm < efi::size(rpmBins); rpm++) {
			const float fill = getFill(load, rpm);
			// Rich where the cylinders are full, close to stoichiometric elsewhere. Estimated, cautious.
			config->lambdaTable[load][rpm] = interpolateClamped(0.70f, 0.95f, 0.95f, 0.85f, fill);
			config->ignitionTable[load][rpm] = fullThrottle[rpm] + interpolateClamped(0.4f, 12, 1, 0, fill);
		}
	}
}

static void setIgnition() {
	// Original coils with a built-in driver. They are full after 2.4 ms at 14 V according to a tuner who measured the
	// same family, who runs them at 2.1: https://forums.linkecu.com/topic/9515-dwell-times-denso-099700-2550/
	// Check the current on these.
	setArrayValues(config->sparkDwellValues, 2.1f);
	engineConfiguration->ignitionDwellForCrankingMs = 4;

	engineConfiguration->useSeparateAdvanceForIdle = true;
	setArrayValues(config->idleAdvance, 12);
	engineConfiguration->useIdleTimingPidControl = true;
}

static void setCamControl() {
	// Timing of the intake cam, 0 to 43 crank degrees of advance. The targets start at 0, cam at rest: the filling table
	// must be right without it before the dyno looks for the best advance.
	setTable(config->vvtTable1, 0);
	// Original conditions: warm engine, and 30 s for the oil to reach the valve
	engineConfiguration->vvtControlMinClt = 60;
	engineConfiguration->vvtActivationDelayMs = 30000;
	engineConfiguration->vvtControlMinRpm = 1000;

	// High lift. The mechanism needs warm oil under pressure: without it a pin can engage half way.
	auto& lift = engineConfiguration->vvlController;
	engineConfiguration->vvlControlEnabled = true;
	lift.activationRpm = liftRpm;
	lift.activationRpmWindow = liftRpmWindow;
	lift.minimumClt = 65;
	lift.minimumOilPressure = 250;
	// Stays on up to the rev limiter: coming back to the small lift at full speed would be a jolt for nothing
	lift.deactivationRpm = 9000;
	lift.deactivationRpmWindow = 100;
	lift.minimumTps = 0;
	lift.maximumMap = 0;
	lift.maximumAfr = 0;
	// The filling table already holds the extra air
	lift.fuelAdderPercent = 0;
	lift.ignitionRetard = 0;
}

static void setIdle(float coldOpening, float hotOpening) {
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
			row[i] = interpolateClamped(0, coldOpening, 80, hotOpening, config->cltIdleCorrBins[i]);
		}
	}
	setArrayValues(config->cltCrankingCorr, coldOpening + 10);
}

// minLoad: the mixture is watched above this load
static void setLimits(float minLoad) {
	// Lotus allows 8000 rpm continuously and 8500 for a moment. The oil pump and the lift bolts of the early engines
	// break first: raise it only with a stronger pump, the later bolts and a baffled oil sump.
	engineConfiguration->rpmHardLimit = 8000;
	engineConfiguration->rpmHardLimitHyst = 100;
	// Cold oil, below the high lift, then hot coolant
	static constexpr int16_t limitTemperature[CLT_LIMITER_CURVE_SIZE] = {60, 70, 108, 115};
	static constexpr uint16_t limitRpm[CLT_LIMITER_CURVE_SIZE] = {5500, 8000, 8000, 4000};
	engineConfiguration->useCltBasedRpmLimit = true;
	copyArray(config->cltRevLimitRpmBins, limitTemperature);
	copyArray(config->cltRevLimitRpm, limitRpm);
	// The throttle closes first, the cut is the last resort
	engineConfiguration->etbRevLimitStart = 7750;
	engineConfiguration->etbRevLimitRange = 250;
	engineConfiguration->limpRpmLimit = 4500;

	engineConfiguration->etbJamTimeout = 0.5f;
	engineConfiguration->etbJamDetectThreshold = 10;

	// Leaner than the target by this much under load: something is wrong with the fuel, cut
	engineConfiguration->lambdaProtectionEnable = true;
	engineConfiguration->lambdaProtectionMinLoad = minLoad;
	engineConfiguration->lambdaProtectionMinTps = 40;
	engineConfiguration->lambdaProtectionMinRpm = 3000;
	engineConfiguration->lambdaProtectionTimeout = 0.5f;
	engineConfiguration->lambdaProtectionRestoreLoad = minLoad - 20;
	engineConfiguration->lambdaProtectionRestoreTps = 15;
	engineConfiguration->lambdaProtectionRestoreRpm = 2500;
	setLinearCurve(config->lambdaMaxDeviationLoadBins, minLoad, 100, 1);
	setLinearCurve(config->lambdaMaxDeviationRpmBins, 3000, 7500, 1);
	setTable(config->lambdaMaxDeviationTable, 0.08f);

	// Toyota gives 39 kPa at idle for this engine, hot, and 294 at 3000 rpm for its cousin the 1ZZ-FE. Below that, with margin.
	static constexpr uint16_t oilRpm[8] = {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000};
	static constexpr float oilPressure[8] = {30, 100, 200, 250, 280, 280, 280, 280};
	engineConfiguration->minOilPressureAfterStart = 30;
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

// Share of the maximum torque. Lines: throttle opening, columns: engine speed, see setScriptData
static constexpr uint8_t plenumTorque[SCRIPT_TABLE_8][SCRIPT_TABLE_8] = {
	{0, 0, 0, 0, 0, 0, 0, 0},
	{42, 11, 0, 0, 0, 0, 0, 0},
	{61, 40, 13, 0, 0, 0, 0, 0},
	{65, 67, 40, 17, 4, 0, 0, 0},
	{66, 80, 70, 53, 37, 28, 18, 6},
	{67, 84, 85, 82, 74, 73, 66, 53},
	{67, 85, 89, 91, 89, 95, 92, 81},
	{67, 85, 89, 93, 93, 100, 99, 88},
};
static constexpr uint8_t itbTorque[SCRIPT_TABLE_8][SCRIPT_TABLE_8] = {
	{19, 3, 0, 0, 0, 0, 0, 0},
	{40, 32, 18, 5, 0, 0, 0, 0},
	{52, 43, 34, 24, 16, 13, 5, 0},
	{58, 57, 43, 34, 28, 27, 24, 16},
	{60, 71, 59, 50, 42, 40, 36, 27},
	{60, 76, 77, 75, 67, 67, 60, 49},
	{61, 77, 82, 87, 88, 95, 91, 79},
	{61, 78, 83, 89, 91, 100, 100, 90},
};

// Values read by the scripts of exige/lua and by exige_pdm.cpp, found by name
static void setScriptData(const uint8_t (&torque)[SCRIPT_TABLE_8][SCRIPT_TABLE_8]) {
	// Share of the maximum torque, for the traction control of the ABS module. Estimated from the filling.
	static constexpr int16_t torqueThrottle[SCRIPT_TABLE_8] = {0, 5, 10, 16, 25, 40, 65, 100};
	static constexpr int16_t torqueRpm[SCRIPT_TABLE_8] = {800, 2000, 3500, 5000, 6000, 6600, 7300, 8000};
	strcpy(config->scriptTableName[0], "TorquePct");
	copyArray(config->scriptTable1LoadBins, torqueThrottle);
	copyArray(config->scriptTable1RpmBins, torqueRpm);
	copyTable(config->scriptTable1, torque);

	static constexpr float fanBins[SCRIPT_CURVE_8] = {70, 85, 90, 94, 98, 102, 110, 120};
	static constexpr float fanDuty[SCRIPT_CURVE_8] = {0, 0, 30, 60, 100, 100, 100, 100};
	static constexpr float fan2Duty[SCRIPT_CURVE_8] = {0, 0, 0, 0, 50, 100, 100, 100};
	static constexpr float waterPumpBins[SCRIPT_CURVE_8] = {0, 40, 60, 75, 85, 92, 98, 110};
	static constexpr float waterPumpDuty[SCRIPT_CURVE_8] = {20, 20, 30, 45, 65, 85, 100, 100};
	// C64 six-speed, by gear, final drive 4.529: https://wiki.seloc.org/a/Toyota_Gearboxes
	static constexpr float gears[SCRIPT_CURVE_8] = {1, 2, 3, 4, 5, 6, 7, 8};
	static constexpr float ratios[SCRIPT_CURVE_8] = {3.166f, 2.05f, 1.481f, 1.166f, 0.916f, 0.815f, 0.815f, 0.815f};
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
		{"LeverSelRev", 25},
		{"LeverSelLow", 50},
		{"LeverSelHigh", 75},
		{"LeverEngFwd", 70},
		{"LeverEngBack", 30},
		{"BlipGain", 1},
		{"BlipMax", 30},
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

static void setCommon() {
	setEngine();
	setPins();
	setSensors();
	setFuel();
	setFuelRail();
	setFuelPump();
	setIgnition();
	setCamControl();
	setShiftCut();

	// The bus of the car, see exige/can/exige.dbc
	engineConfiguration->canBaudRate = B1MBPS;
	engineConfiguration->canSleepPeriodMs = 20;
	engineConfiguration->exigePdmCanEnabled = true;
}

void setExige2zz() {
	setCommon();
	setOriginalThrottle();
	setOriginalInjectors();
	setPlenumAir();
	setMixtureAndAdvance(manifoldBins, getPlenumFill);
	// a single throttle opens further than four for the same air
	setIdle(45, 20);
	setLimits(60);
	setScriptData(plenumTorque);
}

void setExige2zzItb() {
	setCommon();
	setTwoRowsOfInjectors();
	setItbAir();
	setMixtureAndAdvance(throttleBins, getItbFill);
	setIdle(20, 5);
	setLimits(40);
	setScriptData(itbTorque);
}
