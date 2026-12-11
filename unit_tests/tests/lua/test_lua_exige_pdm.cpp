/*
 * Exige S1 project: checks the ECU to PDM command script against the project's CAN message table.
 */

#include "pch.h"
#include "rusefi_lua.h"

#include <filesystem>
#include <fstream>
#include <sstream>

static std::string readExigePdmScript() {
	// __FILE__ is relative to the unit_tests folder, which is also where the test binary runs
	auto path = std::filesystem::path(__FILE__).parent_path() / "../../../exige/lua/ecu_pdm_tx.lua";
	std::ifstream in(path);
	std::stringstream content;
	content << in.rdbuf();
	return content.str();
}

// Stand-ins for firmware hooks that unit tests do not provide, with values the checks control
static const char* pdmStubs = R"(
outputs = { isFuelPumpOn = 1, fuelPumpDuty = 62.3 }
function getOutput(name)
	return outputs[name]
end
function setTickRate(hz)
end
curves = { FanDuty = 1, WaterPumpDuty = 2 }
function findCurveIndex(name)
	return curves[name]
end
function curve(index, x)
	-- FanDuty: 0 % up to 90 C then 50 %; WaterPumpDuty: 30 % + 1 % per degree above 60 C
	if index == 1 then
		if x < 90 then return 0 end
		return 50
	end
	if x < 60 then return 30 end
	return 30 + (x - 60)
end
sensors = { CLT = 95, RPM = 3000 }
function getSensor(name)
	return sensors[name]
end
)";

static const char* pdmChecks = R"(
function testFunc()
	local frame = buildPdmCommand()
	-- 62.3 % -> 125 (0.5 % steps), fan 1 at 50 % -> 100, no Fan2Duty curve -> 255,
	-- water pump 30 + 35 = 65 % -> 130
	if frame[1] ~= 125 then return 1 end
	if frame[2] ~= 100 then return 2 end
	if frame[3] ~= 255 then return 3 end
	if frame[4] ~= 130 then return 4 end
	-- engine running and pump requested
	if frame[5] ~= 3 then return 5 end
	if frame[8] ~= 1 then return 6 end

	-- Counter increments on every frame
	frame = buildPdmCommand()
	if frame[8] ~= 2 then return 7 end

	-- Pump not requested: zero duty, flag cleared
	outputs.isFuelPumpOn = 0
	sensors.RPM = 0
	frame = buildPdmCommand()
	if frame[1] ~= 0 or frame[5] ~= 0 then return 8 end

	-- Coolant temperature lost: cooling at full duty
	sensors.CLT = nil
	frame = buildPdmCommand()
	if frame[2] ~= 200 or frame[4] ~= 200 then return 9 end

	return 0
end
)";

TEST(LuaExige, PdmCommandScriptEncodesMessageTable) {
	std::string script = readExigePdmScript();
	ASSERT_FALSE(script.empty()) << "exige/lua/ecu_pdm_tx.lua not found";

	std::string full = std::string(pdmStubs) + script + pdmChecks;
	EXPECT_EQ(testLuaReturnsNumber(full.c_str()), 0);
}
