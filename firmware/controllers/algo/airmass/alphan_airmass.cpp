#include "pch.h"

#include "alphan_airmass.h"
#include "fuel_math.h"
#include "thermistors.h"

float AlphaNAirmass::getReferencePressure() {
	if (!engineConfiguration->alphaNUseAirboxPressure) {
		return STD_ATMOSPHERE;
	}

	// Individual throttle bodies breathe from the airbox: a ram-air scoop raises its pressure
	// with vehicle speed, and the cylinder filling rises with it. If the airbox value is lost
	// (for example the CAN message stops), ambient pressure is the closest fallback.
	auto airbox = Sensor::get(SensorType::AirboxPressure);
	if (airbox.Valid) {
		return airbox.Value;
	}

	return Sensor::get(SensorType::BarometricPressure).value_or(STD_ATMOSPHERE);
}

bool AlphaNAirmass::isMapFallbackActive() {
	return engineConfiguration->fuelAlgorithm == engine_load_mode_e::LM_ALPHA_N
		&& engineConfiguration->alphaNMapFallbackVe > 0
		&& !Sensor::get(SensorType::Tps1).Valid;
}

AirmassResult AlphaNAirmass::getMapFallbackAirmass(bool postState) {
	auto map = Sensor::get(SensorType::Map);
	if (engineConfiguration->alphaNMapFallbackVe == 0 || !map.Valid) {
		// Nothing left to measure the air with: stop the engine.
		return {};
	}

	// The VE table is indexed by throttle position, so it is of no use here: a fixed VE applied
	// to the measured pressure is plain speed density.
	float ve = engineConfiguration->alphaNMapFallbackVe;
	float iatK = convertCelsiusToKelvin(Sensor::get(SensorType::Iat).value_or(STD_IAT));

	// The ignition and lambda tables still expect a throttle position. An individual throttle
	// fills the cylinder long before it is wide open, so the share of atmospheric pressure is
	// always above the real opening: less advance and a richer target, the safe side of both.
	float load = clampF(0, 100 * map.Value / getReferencePressure(), 100);

	if (postState) {
		engine->engineState.currentVe = ve;
		engine->engineState.veTableYAxis = load;
	}

	return {
		getAirmassImpl(ve * PERCENT_DIV, map.Value, iatK),
		load
	};
}

AirmassResult AlphaNAirmass::getAirmass(float rpm, bool postState) {
	auto tps = Sensor::get(SensorType::Tps1);

	if (!tps.Valid) {
		// The table cannot be read without TPS: run on MAP if the tune allows it, else stop the engine.
		return getMapFallbackAirmass(postState);
	}

	// In this case, VE directly describes the cylinder filling relative to the ideal
	float ve = getVe(rpm, tps.Value, postState);

	// optionally use real IAT instead of fixed air temperature
	constexpr float standardIat = STD_IAT;	// std atmosphere temperature
	float iat = engineConfiguration->alphaNUseIat
		? Sensor::get(SensorType::Iat).value_or(standardIat)
		: standardIat;

	float iatK = iat + 273/* todo reuse C_K_OFFSET which would require adjusting unit tests*/;

	mass_t airmass = getAirmassImpl(
		ve,
		getReferencePressure(),
		iatK
	);

	return {
		airmass,
		tps.Value
	};
}
