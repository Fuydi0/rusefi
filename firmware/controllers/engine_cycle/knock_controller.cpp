/**
 * @file knock_controller.cpp
 * @brief High-level knock control logic.
 *
 * This module handles the response to detected knock events.
 * Key responsibilities:
 * 1. Tracking per-cylinder knock levels and peak values.
 * 2. Comparing current noise levels against an RPM-based threshold.
 * 3. Calculating ignition timing retard and fuel trim enrichment when knock is detected.
 * 4. Gradually decaying (re-applying) timing and fuel trims back to base values when no knock is present.
 *
 * @date Apr 04, 2021
 * @author Andrey Gusakov
 */

#include "pch.h"
#include "knock_logic.h"

int getCylinderKnockBank(uint8_t cylinderNumber) {
	// C/C++ can't index in to bit fields, we have to provide lookup ourselves
	switch (cylinderNumber) {
		case 0:
			return engineConfiguration->knockBankCyl1;
		case 1:
			return engineConfiguration->knockBankCyl2;
		case 2:
			return engineConfiguration->knockBankCyl3;
		case 3:
			return engineConfiguration->knockBankCyl4;
		case 4:
			return engineConfiguration->knockBankCyl5;
		case 5:
			return engineConfiguration->knockBankCyl6;
		case 6:
			return engineConfiguration->knockBankCyl7;
		case 7:
			return engineConfiguration->knockBankCyl8;
		case 8:
			return engineConfiguration->knockBankCyl9;
		case 9:
			return engineConfiguration->knockBankCyl10;
		case 10:
			return engineConfiguration->knockBankCyl11;
		case 11:
			return engineConfiguration->knockBankCyl12;
		default:
			return 0;
	}
}

	/**
	 * Main entry point for a processed knock event.
	 * 1. Checks if the detected level (dBv) exceeds the threshold.
	 * 2. Updates per-cylinder and global peak detectors.
	 * 3. If knock is confirmed:
	 *    - Increments the total knock count.
	 *    - Calculates timing retard based on 'knockRetardAggression'.
	 *    - Calculates fuel trim enrichment based on 'knockFuelTrimAggression'.
	 *    - Clamps adjustments to configured maximums.
	 */
bool KnockControllerBase::onKnockSenseCompleted(uint8_t cylinderNumber, float dbv, efitick_t lastKnockTime) {
	if (cylinderNumber >= MAX_CYLINDER_COUNT) {
		return false;
	}

	m_knockRawCyl[cylinderNumber] = dbv;
	m_knockWindowsCyl[cylinderNumber]++;
	if (dbv >= engineConfiguration->knockSensorMinLevel) {
		m_silentWindows[cylinderNumber] = 0;
	}

	// Adjust by the user-configured gain for this cylinder
	dbv += m_gain[cylinderNumber];

	bool isKnock = dbv > m_knockThreshold;

	// Per-cylinder peak detector
	float cylPeak = peakDetectors[cylinderNumber].detect(dbv, lastKnockTime);
	m_knockCyl[cylinderNumber] = static_cast<int8_t>(roundf(cylPeak));

	// All-cylinders peak detector
	m_knockLevel = allCylinderPeakDetector.detect(dbv, lastKnockTime);

	if (isKnock) {
		m_knockCount++;
		m_knockCountCyl[cylinderNumber]++;

		auto baseTiming = engine->engineState.timingAdvance[cylinderNumber];

		// TODO: 20 configurable? Better explanation why 20?
		// Calculation order:
		// 1. Calculate the distance from current timing to the maximum allowed retard.
		// 2. Multiply by aggression to get this event's retard amount.
		// 3. Add to total knock retard and CLAMP to maximum.
		// This order ensures we don't retard more than the maximum even with high aggression.
		auto distToMinimum = baseTiming - (-20);

		// percent -> ratio = divide by 100
		auto retardFraction = engineConfiguration->knockRetardAggression * 0.01f;
		auto retardAmount = distToMinimum * retardFraction;

    // TODO: remove magic 30% m_maximumFuelTrim?
    auto maximumFuelTrim = 0.3f;

		// Calculation order:
		// 1. Clamp the fuel trim to the maximum configured or hardcoded limit.
		// 2. Multiply by the aggression factor.
		// 3. Convert percentage to multiplier ratio.
		// 4. Update the multiplier and clamp the final value.
		auto  trimFuelFraction = engineConfiguration->knockFuelTrimAggression * 0.01f;
		float trimFuelPercent = clampF(0.f, (float)engineConfiguration->knockFuelTrim, maximumFuelTrim * 100.f);
		float trimFuelAmountPercent = trimFuelPercent * trimFuelFraction;
		float trimFuelAmount = trimFuelAmountPercent / 100.f;

		{
			// Adjust knock retard under lock
			chibios_rt::CriticalSectionLocker csl;

			m_lastKnockTimer.reset(lastKnockTime);

			if (engineConfiguration->knockRetardPerCylinder) {
				m_retardCyl[cylinderNumber] = clampF(0.f, m_retardCyl[cylinderNumber] + retardAmount, m_maximumRetard);
				m_knockRetard = maxF(m_knockRetard, m_retardCyl[cylinderNumber]);
			} else {
				auto newRetard = m_knockRetard + retardAmount;
				m_knockRetard = clampF(0.f, newRetard, m_maximumRetard);
			}

			auto newFuelTrim = m_knockFuelTrimMultiplier + trimFuelAmount;
			m_knockFuelTrimMultiplier = clampF(0.f, newFuelTrim, maximumFuelTrim);
		}
	}

	return isKnock;
}

float KnockControllerBase::getKnockRetard() const {
	return m_knockRetard;
}

float KnockControllerBase::getCylinderKnockRetard(size_t cylinderNumber) const {
	return engineConfiguration->knockRetardPerCylinder ? m_retardCyl[cylinderNumber] : m_knockRetard;
}

uint32_t KnockControllerBase::getKnockCount() const {
	return m_knockCount;
}

float KnockControllerBase::getFuelTrimMultiplier() const {
	return 1.0f + m_knockFuelTrimMultiplier;
}

// Called from the spark event, in interrupt context
void KnockControllerBase::onKnockWindowOpened(uint8_t cylinderNumber) {
	if (!m_isSensorCheckActive || cylinderNumber >= MAX_CYLINDER_COUNT) {
		return;
	}

	// Cleared by the first level which is loud enough. Counting sparks rather than levels also catches
	// an ADC which stopped sampling, and an ignition cut does not look like a dead sensor.
	if (m_silentWindows[cylinderNumber] < UINT8_MAX) {
		m_silentWindows[cylinderNumber]++;
	}
}

/**
 * A disconnected knock sensor hears nothing, which looks exactly like an engine which does not knock.
 * Mechanical noise tells the two apart: above some RPM a working sensor always hears it.
 */
void KnockControllerBase::checkSensor(bool isSuppressed) {
	// Two seconds at 3000 RPM, less than one at 7000
	constexpr uint8_t silentWindowsToLose = 50;

	if (engine->rpmCalculator.isStopped()) {
		// A sensor with a loose connector would come and go: it only gets another chance after a restart.
		isKnockSensorLost = false;
	}

	float rpm = Sensor::getOrZero(SensorType::Rpm);
	m_isSensorCheckActive = engineConfiguration->enableSoftwareKnock
		&& engineConfiguration->knockSensorLostRetard > 0
		&& !isSuppressed
		&& rpm > 0
		&& rpm >= engineConfiguration->knockSensorCheckRpm;

	if (!m_isSensorCheckActive) {
		memset(m_silentWindows, 0, sizeof(m_silentWindows));
		return;
	}

	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		if (!isKnockSensorLost && m_silentWindows[i] >= silentWindowsToLose) {
			isKnockSensorLost = true;
			warning(ObdCode::OBD_Knock_Sensor_1_Circuit_Low, "Knock sensor lost: hears nothing on cylinder %d", (int)i + 1);
		}
	}
}

float KnockControllerBase::reapplyTiming(float retard, float amount) const {
	// don't allow retard to go negative
	float newRetard = maxF(retard - amount, 0);

	// Nothing can hear knock any more: stay on the safe side of it. Once the sensor is back,
	// timing returns at the usual rate.
	return isKnockSensorLost ? maxF(newRetard, engineConfiguration->knockSensorLostRetard) : newRetard;
}

	/**
	 * Periodic callback (typically every 10ms via FAST_CALLBACK_PERIOD_MS).
	 * 1. Updates RPM-dependent thresholds and limits.
	 * 2. Checks for TPS-based suppression (disables knock control at low TPS).
	 * 3. Decays the current knock retard and fuel trim back towards zero
	 *    based on configured 'reapplyRate' parameters.
	 */
void KnockControllerBase::onFastCallback() {
	constexpr auto callbackPeriodSeconds = FAST_CALLBACK_PERIOD_MS / 1000.0f;

	auto applyRetardAmount = engineConfiguration->knockRetardReapplyRate * callbackPeriodSeconds;
	auto applyFuelAmount = engineConfiguration->knockFuelTrimReapplyRate * 0.01f * callbackPeriodSeconds;

	// disable knock suppression then deceleration
	// An unknown throttle position is not a closed throttle: the engine may be running on its MAP fallback
	auto tps = Sensor::get(SensorType::Tps1);
	bool isSuppressed = tps && tps.Value < engineConfiguration->knockSuppressMinTps;

	checkSensor(isSuppressed);

	{
		// Adjust knock retard under lock
		chibios_rt::CriticalSectionLocker csl;

		if (isSuppressed) {
			m_knockRetard = 0;
			m_knockFuelTrimMultiplier = 0;
			setArrayValues(m_retardCyl, 0.0f);
		} else {
			// Reduce knock retard at the requested rate
			if (engineConfiguration->knockRetardPerCylinder) {
				m_knockRetard = 0;
				for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
					m_retardCyl[i] = reapplyTiming(m_retardCyl[i], applyRetardAmount);
					m_knockRetard = maxF(m_knockRetard, m_retardCyl[i]);
				}
			} else {
				m_knockRetard = reapplyTiming(m_knockRetard, applyRetardAmount);
			}

			// Reduce fuel trim at the requested rate, don't allow trim to go negative
			m_knockFuelTrimMultiplier = maxF(m_knockFuelTrimMultiplier - applyFuelAmount, 0);
		}

		hasKnockRecently = !m_lastKnockTimer.hasElapsedSec(0.5f);
	}

	hasKnockRetardNow = m_knockRetard > 0;
	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		m_knockRetardCyl[i] = getCylinderKnockRetard(i);
	}

	if (isSuppressed) {
		return;
	}

	m_knockThreshold = getKnockThreshold();
	m_maximumRetard = getMaximumRetard();

	auto rpm = Sensor::getOrZero(SensorType::Rpm);
	auto load = getIgnitionLoad();

	for (size_t i = 0; i < engineConfiguration->cylindersCount; i++) {
		m_gain[i] = static_cast<int8_t>(interpolate3d(
			config->knockGains[i].table,
			config->knockGainLoadBins, load,
			config->knockGainRpmBins, rpm
		));
	}
}

float KnockController::getKnockThreshold() const {
	return interpolate2d(
		Sensor::getOrZero(SensorType::Rpm),
		config->knockNoiseRpmBins,
		config->knockBaseNoise
	);
}

float KnockController::getMaximumRetard() const {
	return
		interpolate3d(
			config->maxKnockRetardTable,
			config->maxKnockRetardLoadBins, getIgnitionLoad(),
			config->maxKnockRetardRpmBins, Sensor::getOrZero(SensorType::Rpm)
		);
}

// This callback is to be implemented by the knock sense driver
__attribute__((weak)) void onStartKnockSampling(uint8_t cylinderNumber, float samplingTimeSeconds, uint8_t channelIdx) {
	UNUSED(cylinderNumber);
	UNUSED(samplingTimeSeconds);
	UNUSED(channelIdx);
}

#if EFI_SOFTWARE_KNOCK
static uint8_t cylinderNumberCopy;

// Called when its time to start listening for knock
// Does some math, then hands off to the driver to start any sampling hardware
static void startKnockSampling(Engine* p_engine) {
	// todo: why do we pass engine as parameter? is that for unit tests?
	if (!p_engine->rpmCalculator.isRunning()) {
		return;
	}

	// Convert sampling angle to time
	float samplingSeconds = engine->rpmCalculator.oneDegreeUs * engineConfiguration->knockSamplingDuration / US_PER_SECOND_F;

	// Look up which channel this cylinder uses
	auto channel = getCylinderKnockBank(cylinderNumberCopy);

	// Call the driver to begin sampling
	onStartKnockSampling(cylinderNumberCopy, samplingSeconds, channel);
}

#endif // EFI_SOFTWARE_KNOCK

/**
 * Triggered when a spark plug fires to schedule the knock detection window.
 * rusEFI uses a crank-angle based window for knock detection.
 */
void Engine::onSparkFireKnockSense(uint8_t cylinderNumber, efitick_t nowNt) {
#if EFI_UNIT_TEST
	if (onSparkFireKnockSenseForTests) {
		onSparkFireKnockSenseForTests(cylinderNumber);
	}
#endif // EFI_UNIT_TEST
	module<KnockController>()->onKnockWindowOpened(cylinderNumber);
#if EFI_SOFTWARE_KNOCK
	cylinderNumberCopy = cylinderNumber;
	scheduleByAngle(nullptr, nowNt,
			/*angle*/engineConfiguration->knockDetectionWindowStart, action_s::make<startKnockSampling>(static_cast<Engine*>(engine)));
#else
	UNUSED(cylinderNumber);
	UNUSED(nowNt);
#endif
}
