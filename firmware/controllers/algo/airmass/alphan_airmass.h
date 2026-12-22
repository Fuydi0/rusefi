#pragma once

#include "speed_density_base.h"

class AlphaNAirmass : public SpeedDensityBase {
public:
	explicit AlphaNAirmass(const ValueProvider3D& veTable) : SpeedDensityBase(veTable) {}

	AirmassResult getAirmass(float rpm, bool postState) override;

	// Pressure the VE table is referenced to, in kPa
	static float getReferencePressure();

	// [tag:alpha_n_map_fallback] True while Alpha-N has lost the throttle position and is allowed
	// to run on MAP. Limits rpm (LimpManager) and freezes the long term fuel trim.
	static bool isMapFallbackActive();

private:
	static AirmassResult getMapFallbackAirmass(bool postState);
};
