/**
 * @file flex_fuel_content.cpp
 */

#include "pch.h"
#include "flex_fuel_content.h"

void FlexFuelContent::onSlowCallback() {
	auto measured = Sensor::get(SensorType::FuelEthanolPercent);
	if (measured) {
		m_lastMeasured = measured.Value;
	}
}

expected<float> FlexFuelContent::get() const {
	auto measured = Sensor::get(SensorType::FuelEthanolPercent);
	if (measured) {
		return measured.Value;
	}

	if (engineConfiguration->flexFallbackEthanol == 0 || !Sensor::hasSensor(SensorType::FuelEthanolPercent)) {
		return unexpected;
	}

	return m_lastMeasured.value_or(engineConfiguration->flexFallbackEthanol);
}
