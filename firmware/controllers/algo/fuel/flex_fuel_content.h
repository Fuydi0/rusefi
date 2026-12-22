/**
 * @file flex_fuel_content.h
 *
 * Ethanol content to compute fuel with, including when the flex fuel sensor is lost.
 */

#pragma once

#include "engine_module.h"
#include <rusefi/expected.h>

class FlexFuelContent : public EngineModule {
public:
	void onSlowCallback() override;

	/**
	 * Sensor value if it is good. Otherwise, if flexFallbackEthanol is set, the last content
	 * measured since power-on, then flexFallbackEthanol. Unexpected when nothing applies: the
	 * caller then behaves as if there was no flex fuel sensor.
	 *
	 * [tag:flex_fuel_fallback] For fuel quantities only. Ignition tables blend on the sensor itself
	 * and drop the ethanol advance when it is lost: more fuel and less advance are the safe sides.
	 */
	expected<float> get() const;

private:
	expected<float> m_lastMeasured = unexpected;
};
