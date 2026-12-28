/*
 * Exige S1 project: checks the gear lever, automatic rev-matching and flat-shift script,
 * the low coolant rpm limit, and that all project ECU scripts load together as one Lua script.
 */

#include "pch.h"
#include "rusefi_lua.h"

#include <filesystem>
#include <fstream>
#include <sstream>

static std::string readExigeFile(const char* name) {
	// __FILE__ is relative to the unit_tests folder, which is also where the test binary runs
	auto path = std::filesystem::path(__FILE__).parent_path() / "../../../exige/lua" / name;
	std::ifstream in(path);
	std::stringstream content;
	content << in.rdbuf();
	return content.str();
}

// Stand-ins for firmware hooks that unit tests do not provide, with values the checks control
static const char* shiftStubs = R"(
sensors = { AuxLinear1 = 65, AuxLinear2 = 90, RPM = 5000, AcceleratorPedal = 0 }
function getSensor(name)
	return sensors[name]
end
outputs = { etb1targetWithIdlePosition = 3 }
clutchSwitch = true
function getDigital(index)
	return clutchSwitch
end
function getOutput(name)
	return outputs[name]
end
calibrations = { limpRpmLimit = 4500 }
function getCalibration(name)
	return calibrations[name] or 4294967295
end
function findSetting(name, default)
	return default
end
function findCurveIndex(name)
	return nil
end
etbAdd = 0
function setEtbAdd(value)
	etbAdd = value
end
torqueReduction = false
function setTorqueReductionState(value)
	torqueReduction = value
end
fuelDisabled = false
function setFuelDisabled(value)
	fuelDisabled = value
end
function setTickRate(hz)
end
function canRxAdd(id)
end
sent = 0
function txCan(bus, id, ext, data)
	sent = sent + 1
end
)";

static const char* shiftChecks = R"(
local function near(value, expected)
	return math.abs(value - expected) < 0.01
end

local function setLever(sel, eng)
	sensors.AuxLinear1 = sel
	sensors.AuxLinear2 = eng
end

-- Clutch: switch read by the ECU and pedal position from the chassis module (0x301), in %
local counter = 0
local position = 100
local function setClutch(down)
	clutchSwitch = down
	position = down and 100 or 0
end

local function step()
	if position ~= nil then
		counter = counter + 1
		local raw = math.floor(position * 100 + 0.5)
		onCanRx(0, 0x301, 8, { 0, 0, 0, 0, raw % 256, math.floor(raw / 256), 0, counter % 256 })
	end
	readInputs()
	updateShift()
end

-- Rev-matched 3 -> 2 downshift started at 5000 rpm, engine now at 4000 rpm
local function downshift()
	setLever(65, 90) sensors.RPM = 5000 step()
	setLever(65, 50) step()
	setLever(35, 10) sensors.RPM = 4000 step()
end

function testFunc()
	-- Gate decoding
	setLever(35, 90) if decodeLever() ~= 1 then return 1 end
	setLever(35, 10) if decodeLever() ~= 2 then return 2 end
	setLever(65, 90) if decodeLever() ~= 3 then return 3 end
	setLever(65, 10) if decodeLever() ~= 4 then return 4 end
	setLever(95, 90) if decodeLever() ~= 5 then return 5 end
	setLever(95, 10) if decodeLever() ~= 6 then return 6 end
	setLever(65, 50) if decodeLever() ~= 0 then return 7 end
	-- Reverse, fully to the left and forward. Nothing behind it.
	setLever(5, 90) if decodeLever() ~= -1 then return 8 end
	setLever(5, 10) if decodeLever() ~= 0 then return 9 end

	-- Downshift 3 -> 2 at 5000 rpm, clutch down, braking (pedal released)
	setLever(65, 90) sensors.RPM = 5000 step()
	setLever(65, 50) step()
	if torqueReduction then return 10 end
	setLever(35, 50) step()
	setLever(35, 10) sensors.RPM = 3500 step()
	-- Target 5000 * 2.05 / 1.481 = 6921 rpm: gap 3421 rpm -> 34 %, capped at 30 %
	if not near(etbAdd, 30) then return 11 end
	sensors.RPM = 6800 step()
	if not near(etbAdd, (5000 * 2.05 / 1.481 - 6800) / 100) then return 12 end
	sensors.RPM = 7100 step()
	if etbAdd ~= 0 then return 13 end

	-- Clutch released during the blip ends it
	setLever(65, 90) sensors.RPM = 5000 step()
	setLever(65, 50) step()
	setLever(35, 10) sensors.RPM = 4000 step()
	if etbAdd <= 0 then return 14 end
	setClutch(false) step()
	if etbAdd ~= 0 then return 15 end

	-- Driver blipping himself: no automatic blip
	setClutch(true)
	setLever(65, 90) sensors.RPM = 5000 step()
	setLever(65, 50) sensors.AcceleratorPedal = 40 step()
	setLever(35, 10) sensors.RPM = 4000 step()
	if etbAdd ~= 0 then return 16 end
	sensors.AcceleratorPedal = 0

	-- Blip stops after half a second even if the target is never reached
	setLever(65, 90) sensors.RPM = 5000 step()
	setLever(65, 50) step()
	setLever(35, 10) sensors.RPM = 4000
	for i = 1, 50 do
		step()
	end
	if etbAdd ~= 0 then return 17 end

	-- 6 -> 5: the script knows the sixth gear. Target 5000 * 0.916 / 0.815 = 5620 rpm
	setLever(95, 10) sensors.RPM = 5000 step()
	setLever(95, 50) step()
	setLever(95, 90) step()
	if not near(etbAdd, (5000 * 0.916 / 0.815 - 5000) / 100) then return 18 end
	setClutch(false) step()

	-- Upshift 2 -> 3, clutch up, pedal floored: cut while in neutral
	setClutch(false)
	sensors.AcceleratorPedal = 90
	setLever(35, 10) step()
	setLever(35, 50) step()
	if not torqueReduction then return 20 end
	setLever(65, 50) step()
	if not torqueReduction then return 21 end
	setLever(65, 90) step()
	if torqueReduction then return 22 end
	if etbAdd ~= 0 then return 23 end

	-- Lever sensor lost: cut released
	setLever(65, 50) step()
	if not torqueReduction then return 24 end
	sensors.AuxLinear1 = nil step()
	if torqueReduction then return 25 end

	-- Neutral for longer than half a second: the engine comes back
	setLever(65, 90) step()
	setLever(65, 50)
	for i = 1, 50 do
		step()
		if not torqueReduction then return 26 end
	end
	step()
	if torqueReduction then return 27 end
	-- and is not cut again until a gear has been engaged
	for i = 1, 100 do
		step()
		if torqueReduction then return 28 end
	end
	setLever(65, 90) step()
	setLever(65, 50) step()
	if not torqueReduction then return 29 end
	setLever(65, 90) step()

	-- Accelerator pedal lost: neither cut nor blip
	sensors.AcceleratorPedal = nil
	setLever(65, 50) step()
	if torqueReduction then return 30 end
	setClutch(true)
	downshift()
	if etbAdd ~= 0 then return 31 end
	sensors.AcceleratorPedal = 0

	-- Clutch switch stuck closed, pedal up: the position says no blip
	setClutch(true) position = 0
	downshift()
	if etbAdd ~= 0 then return 32 end
	-- Pedal down but the switch disagrees
	clutchSwitch = false position = 100
	downshift()
	if etbAdd ~= 0 then return 33 end
	-- Pedal half way: the clutch may still bite
	clutchSwitch = true position = 60
	downshift()
	if etbAdd ~= 0 then return 34 end
	-- Both agree
	position = 75
	downshift()
	if etbAdd <= 0 then return 35 end

	-- Position lost during the blip: it ends within 100 ms
	position = nil
	for i = 1, 11 do
		step()
	end
	if etbAdd ~= 0 then return 36 end
	-- Never starts without a position, nor with an invalid one (0xFFFF)
	downshift()
	if etbAdd ~= 0 then return 37 end
	position = 655.35
	downshift()
	if etbAdd ~= 0 then return 38 end

	return 0
end
)";

TEST(LuaExige, ShiftScriptRevMatchesAndCuts) {
	// Lua sensors refuse a type that already has a sensor or a mock value
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	Sensor::resetRegistry();

	std::string script = readExigeFile("ecu_can_rx.lua") + readExigeFile("ecu_shift.lua");
	ASSERT_FALSE(script.empty()) << "exige/lua not found";

	std::string full = std::string(shiftStubs) + script + shiftChecks;
	EXPECT_EQ(testLuaReturnsNumber(full.c_str()), 0);
}

static const char* mainChecks = R"(
function testFunc()
	-- 100 ticks = one second: the module chassis command (0x101, ecu_abs.lua) goes out
	-- 100 times. The PDM command comes from the firmware, see exige_pdm.cpp
	for i = 1, 100 do
		onTick()
	end
	return sent
end
)";

static const char* protectChecks = R"(
-- PDM status frame: byte 3 holds the flags, byte 7 the counter
local counter = 0
local function pdmStatusFrame(flags)
	counter = counter + 1
	onCanRx(0, 0x502, 8, { 0, 0, 0, flags, 0, 0, 0, counter })
end

-- Throttle monitor frame (0x305): state 1 = active, 2 = unavailable
local function monitorFrame(state)
	counter = counter + 1
	onCanRx(0, 0x305, 8, { state, 0, 0, 0, 0, 0, 0, counter })
end

function testFunc()
	sensors.RPM = 6000

	-- Throttle monitor never heard: rpm limited
	onTick()
	if not fuelDisabled then
		return 10
	end
	monitorFrame(1)

	-- Coolant level fine: no cut at any speed
	pdmStatusFrame(0)
	onTick()
	if fuelDisabled then
		return 1
	end

	-- Low coolant (bit 6) above the limit: fuel cut
	pdmStatusFrame(64)
	onTick()
	if not fuelDisabled or not pdmStatus.coolantLow then
		return 2
	end

	-- Just under the limit: still cut, inside the hysteresis
	sensors.RPM = 4400
	onTick()
	if not fuelDisabled then
		return 3
	end

	-- Below limit minus hysteresis: fuel back
	sensors.RPM = 4200
	onTick()
	if fuelDisabled then
		return 4
	end

	-- Inertia switch (bit 5) is decoded, coolant still low
	pdmStatusFrame(96)
	if not pdmStatus.inertiaTripped or not pdmStatus.coolantLow then
		return 5
	end

	-- Level back to normal: limit released even at high speed
	sensors.RPM = 6000
	pdmStatusFrame(0)
	onTick()
	if fuelDisabled then
		return 6
	end

	-- The limit follows the tune, without a restart of the script
	pdmStatusFrame(64)
	sensors.RPM = 4000
	onTick()
	if fuelDisabled then
		return 7
	end
	calibrations.limpRpmLimit = 3500
	onTick()
	if not fuelDisabled then
		return 8
	end
	-- Setting absent from the firmware: 4500 rpm
	calibrations.limpRpmLimit = nil
	sensors.RPM = 4200
	onTick()
	if fuelDisabled then
		return 9
	end

	return 0
end
)";

static std::string allEcuScripts() {
	return readExigeFile("ecu_can_rx.lua")
		+ readExigeFile("ecu_shift.lua")
		+ readExigeFile("ecu_protect.lua")
		+ readExigeFile("ecu_abs.lua")
		+ readExigeFile("ecu_main.lua");
}

TEST(LuaExige, AllEcuScriptsLoadTogether) {
	// findTableIndex and findSetting read the names stored in the tune
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	// Lua sensors refuse a type that already has a sensor or a mock value
	Sensor::resetRegistry();

	std::string full = std::string(shiftStubs) + allEcuScripts() + mainChecks;
	EXPECT_EQ(testLuaReturnsNumber(full.c_str()), 100);

	// The tune stores the script in a fixed-size field: super-uaEFI sets LUA_SCRIPT_SIZE to 25000
	EXPECT_LT(allEcuScripts().size(), 25000u);
}

TEST(LuaExige, LowCoolantLimitsRpm) {
	// findTableIndex and findSetting read the names stored in the tune
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	// Lua sensors refuse a type that already has a sensor or a mock value
	Sensor::resetRegistry();

	std::string full = std::string(shiftStubs) + allEcuScripts() + protectChecks;
	EXPECT_EQ(testLuaReturnsNumber(full.c_str()), 0);
}
