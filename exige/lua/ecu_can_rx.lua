-- Exige S1, ECU super-uaEFI : reception des messages CAN des autres boitiers.
--
-- Suit la « Table des messages CAN » du document de pilotage du projet.
-- Chaque valeur recue est publiee comme capteur rusEFI. Un capteur qui n'est
-- plus mis a jour pendant son delai de perte devient invalide, et le firmware
-- applique son repli (par exemple : pression atmospherique a la place de la
-- pression de boite a air).
--
-- Octets : nombres sur deux octets, octet faible d'abord. Le dernier octet des
-- messages faits maison est un compteur : une trame dont le compteur n'a pas
-- bouge vient d'un boitier fige et est ignoree.

-- Lecture d'un entier non signe sur deux octets (data est indexe a partir de 1)
local function u16(data, index, scale)
	return (data[index] + data[index + 1] * 256) * scale
end

-- Lecture d'un entier signe sur deux octets
local function s16(data, index, scale)
	local value = data[index] + data[index + 1] * 256
	if value >= 32768 then
		value = value - 65536
	end
	return value * scale
end

-- Attention : Sensor.new echoue si le firmware fournit deja ce capteur (par
-- exemple une temperature d'echappement lue par la puce de la carte). Ne pas
-- configurer ces entrees dans le reglage : ces valeurs viennent du CAN.
-- Le firmware rusEFI ne charge pas la bibliotheque de base de Lua : pas de
-- pcall, pairs ni ipairs dans ce script.
local function newSensor(name, timeoutMs)
	local sensor = Sensor.new(name)
	sensor:setTimeout(timeoutMs)
	return sensor
end

-- Delais de perte : environ 4 periodes d'emission
local airbox = newSensor("AirboxPressure", 100)
local fuelTemp = newSensor("FuelTemperature", 500)
local oilTemp = newSensor("OilTemperature", 500)
local egt = {}
for i = 1, 5 do
	egt[i] = newSensor("EGT" .. i, 250)
end
local vehicleSpeed = newSensor("VehicleSpeed", 100)
local wheelSlip = newSensor("WheelSlipRatio", 100)

-- Dernier compteur vu, par numero de message
local lastCounter = {}

-- Vrai si la trame est neuve. Pour les messages sans compteur, toujours vrai.
local function isFresh(id, data)
	local counter = data[8]
	if lastCounter[id] == counter then
		return false
	end
	lastCounter[id] = counter
	return true
end

-- Etat du PDM (message 0x502). Garde la derniere valeur recue : si le PDM se
-- tait, une alerte deja levee reste levee.
pdmStatus = { coolantLow = false, inertiaTripped = false }

-- Vrai si le bit (0 = poids faible) de l'octet est a 1
local function bit(byte, index)
	return math.floor(byte / 2 ^ index) % 2 == 1
end

-- Etat du module ABS (message 0x303, relaye par le module chassis). age compte
-- les pas de 10 ms depuis la derniere trame (ecu_abs.lua l'incremente).
absStatus = { age = 1000, msrRequest = false, asrRequest = false, msrTarget = 0, asrTarget = 100 }

local handlers = {
	-- Module d'entrees moteur, 50 Hz
	[0x400] = function(data)
		airbox:set(u16(data, 1, 0.01))
	end,
	-- Module d'entrees moteur, 10 Hz
	[0x401] = function(data)
		fuelTemp:set(s16(data, 1, 0.1))
		oilTemp:set(s16(data, 3, 0.1))
	end,
	-- Temperatures d'echappement, cylindres 1 a 4, 20 Hz, sans compteur
	[0x403] = function(data)
		for i = 1, 4 do
			egt[i]:set(u16(data, 2 * i - 1, 1))
		end
	end,
	-- Temperature d'echappement du collecteur, 20 Hz
	[0x404] = function(data)
		egt[5]:set(u16(data, 1, 1))
	end,
	-- BCM, 50 Hz : vitesse reelle et patinage
	[0x302] = function(data)
		vehicleSpeed:set(u16(data, 1, 0.01))
		-- rusEFI attend un rapport roues motrices / roues libres : 1 = pas de patinage
		wheelSlip:set(1 + s16(data, 3, 0.01) / 100)
	end,
	-- Module chassis, 100 Hz : etat de l'ABS. Octet 0 : bit 2 demande de baisse de
	-- couple (ASR), bit 3 demande de hausse de couple (MSR). Octets 1 et 2 : cibles
	-- en % du couple maximal (0,39 % par pas).
	[0x303] = function(data)
		absStatus.age = 0
		absStatus.asrRequest = bit(data[1], 2)
		absStatus.msrRequest = bit(data[1], 3)
		absStatus.asrTarget = data[2] * 0.39
		absStatus.msrTarget = data[3] * 0.39
	end,
	-- PDM, etat : octet 3 (data[4]) bit 5 coupe-circuit a inertie declenche,
	-- bit 6 niveau d'eau bas
	[0x502] = function(data)
		pdmStatus.inertiaTripped = bit(data[4], 5)
		pdmStatus.coolantLow = bit(data[4], 6)
	end,
}

-- Messages sans compteur (8 octets de donnees)
local noCounter = { [0x403] = true }

function onCanRx(bus, id, dlc, data)
	local handler = handlers[id]
	if handler == nil or dlc < 8 then
		return
	end
	if not noCounter[id] and not isFresh(id, data) then
		return
	end
	handler(data)
end

canRxAdd(0x302)
canRxAdd(0x303)
canRxAdd(0x400)
canRxAdd(0x401)
canRxAdd(0x403)
canRxAdd(0x404)
canRxAdd(0x502)
