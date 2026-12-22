/*
 * Exige S1 project: checks the ECU CAN receive script against the project's CAN message table.
 */

#include "pch.h"
#include "rusefi_lua.h"

#include <filesystem>
#include <fstream>
#include <sstream>

static std::string readExigeScript() {
	// __FILE__ is relative to the unit_tests folder, which is also where the test binary runs
	auto path = std::filesystem::path(__FILE__).parent_path() / "../../../exige/lua/ecu_can_rx.lua";
	std::ifstream in(path);
	std::stringstream content;
	content << in.rdbuf();
	return content.str();
}

// canRxAdd is not available in unit tests: frames are handed to onCanRx directly
static const char* canRxAddStub = R"(
function canRxAdd(id)
end
)";

static const char* exigeCanChecks = R"(
local function near(value, expected)
	return value ~= nil and math.abs(value - expected) < 0.001
end

function testFunc()
	-- 0x400: airbox pressure 109.18 kPa, counter 1
	onCanRx(0, 0x400, 8, { 0xA6, 0x2A, 0, 0, 0, 0, 0, 1 })
	if not near(getSensor("AirboxPressure"), 109.18) then
		return 1
	end

	-- Same counter again: a frozen sender, the frame is ignored
	onCanRx(0, 0x400, 8, { 0x00, 0x28, 0, 0, 0, 0, 0, 1 })
	if not near(getSensor("AirboxPressure"), 109.18) then
		return 2
	end

	-- Short frame is ignored
	onCanRx(0, 0x400, 2, { 0x00, 0x28, 0, 0, 0, 0, 0, 2 })
	if not near(getSensor("AirboxPressure"), 109.18) then
		return 3
	end

	-- 130 kPa: impossible for an airbox, the sensor lies, not published
	onCanRx(0, 0x400, 8, { 0xC8, 0x32, 0, 0, 0, 0, 0, 3 })
	if not near(getSensor("AirboxPressure"), 109.18) then
		return 11
	end

	-- 0x401: fuel 25.0 C, oil -5.0 C (signed)
	onCanRx(0, 0x401, 8, { 0xFA, 0x00, 0xCE, 0xFF, 0, 0, 0, 7 })
	if not near(getSensor("FuelTemperature"), 25) then
		return 4
	end
	if not near(getSensor("OilTemperature"), -5) then
		return 5
	end

	-- 0x403: EGT 850, 860, 870 C, then 0x404: 880 C and collector 900 C
	onCanRx(0, 0x403, 8, { 0x52, 0x03, 0x5C, 0x03, 0x66, 0x03, 0, 1 })
	onCanRx(0, 0x404, 8, { 0x70, 0x03, 0x84, 0x03, 0, 0, 0, 1 })
	if not near(getSensor("EGT1"), 850) or not near(getSensor("EGT3"), 870)
		or not near(getSensor("EGT4"), 880) or not near(getSensor("EGT5"), 900) then
		return 6
	end

	-- Open thermocouple on cylinder 1 (0xFFFF): not published, the last value ages out
	onCanRx(0, 0x403, 8, { 0xFF, 0xFF, 0x5C, 0x03, 0x66, 0x03, 0, 2 })
	if not near(getSensor("EGT1"), 850) then
		return 9
	end

	-- 0x302: 123.45 km/h, 10 % slip -> ratio 1.1
	onCanRx(0, 0x302, 8, { 0x39, 0x30, 0xE8, 0x03, 0, 0, 0, 3 })
	if not near(getSensor("VehicleSpeed"), 123.45) then
		return 7
	end
	if not near(getSensor("WheelSlipRatio"), 1.1) then
		return 8
	end

	return 0
end
)";

TEST(LuaExige, CanRxScriptDecodesMessageTable) {
	// Lua sensors refuse a type that already has a sensor or a mock value
	Sensor::resetRegistry();

	std::string script = readExigeScript();
	ASSERT_FALSE(script.empty()) << "exige/lua/ecu_can_rx.lua not found";

	std::string full = std::string(canRxAddStub) + script + exigeCanChecks;
	EXPECT_EQ(testLuaReturnsNumber(full.c_str()), 0);
}
