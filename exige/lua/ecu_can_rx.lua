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
-- Valeur invalide (capteur en defaut chez l'emetteur) : 0xFFFF pour un nombre non
-- signe, 0x7FFF pour un nombre signe. Elle n'est pas publiee : le capteur rusEFI
-- arrive au bout de son delai de perte, comme si le boitier s'etait tu.

-- Lecture d'un entier non signe sur deux octets (data est indexe a partir de 1),
-- nil si l'emetteur l'annonce invalide
local function u16(data, index, scale)
	local value = data[index] + data[index + 1] * 256
	if value == 0xFFFF then
		return nil
	end
	return value * scale
end

-- Lecture d'un entier signe sur deux octets
local function s16(data, index, scale)
	local value = data[index] + data[index + 1] * 256
	if value == 0x7FFF then
		return nil
	end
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
	return {
		set = function(self, value)
			if value ~= nil then
				sensor:set(value)
			end
		end,
	}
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

-- Vrai si la trame est neuve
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
-- state : 0 contact coupe, 1 attente de l'ECU, 2 normal, 3 repli, nil si jamais recu.
pdmStatus = { coolantLow = false, inertiaTripped = false, upperInjectorsFault = false }

-- Position de la pedale d'embrayage (message 0x301, module chassis) en % de course
-- enfoncee, nil si le module l'annonce invalide. age : comme absStatus.
clutchPedal = { age = 1000, position = nil }

-- Surveillance des papillons (message 0x305, module chassis). age : comme absStatus.
monitorStatus = { age = 1000, state = 0 }

-- Vrai si le bit (0 = poids faible) de l'octet est a 1
local function bit(byte, index)
	return math.floor(byte / 2 ^ index) % 2 == 1
end

-- Etat du module ABS (message 0x303, relaye par le module chassis). age compte
-- les pas de 10 ms depuis la derniere trame (readInputs l'incremente).
absStatus = { age = 1000, msrRequest = false, asrRequest = false, msrTarget = 0, asrTarget = 100 }

-- Pression de boite a air (kPa), nil si elle est impossible : l'essence en depend
-- directement. L'ecope ajoute au plus 3 kPa et le filtre en retire peu : trop loin
-- de la pression atmospherique, c'est le capteur qui ment. L'ECU repasse alors au
-- bout de 100 ms sur la pression atmospherique.
local function possibleAirbox(value)
	local baro = getSensor("BarometricPressure")
	if value == nil or (baro == nil and (value < 70 or value > 110))
		or (baro ~= nil and math.abs(value - baro) > 8) then
		return nil
	end
	return value
end

-- Valeurs de l'ECU utiles a plusieurs parties, lues une seule fois par pas de 10 ms :
-- toutes raisonnent sur le meme instant. rpm et pedal valent nil si le capteur est perdu.
-- clutchDown : contacteur d'embrayage (getDigital 0), bien moins couteux que getOutput,
-- qui recalcule a chaque appel toutes les donnees du logiciel de reglage.
inputs = { clutchDown = false }

-- Appelee en premier a chaque pas par ecu_main.lua
function readInputs()
	inputs.rpm = getSensor("RPM")
	inputs.pedal = getSensor("AcceleratorPedal")
	inputs.clutchDown = getDigital(0)
	clutchPedal.age = clutchPedal.age + 1
	monitorStatus.age = monitorStatus.age + 1
	absStatus.age = absStatus.age + 1
end

local handlers = {
	-- Module chassis, 100 Hz : octets 4 et 5, position de la pedale d'embrayage
	[0x301] = function(data)
		clutchPedal.age = 0
		clutchPedal.position = u16(data, 5, 0.01)
	end,
	-- Module d'entrees moteur, 50 Hz
	[0x400] = function(data)
		airbox:set(possibleAirbox(u16(data, 1, 0.01)))
	end,
	-- Module d'entrees moteur, 10 Hz
	[0x401] = function(data)
		fuelTemp:set(s16(data, 1, 0.1))
		oilTemp:set(s16(data, 3, 0.1))
	end,
	-- Temperatures d'echappement, cylindres 1 a 3, 20 Hz
	[0x403] = function(data)
		for i = 1, 3 do
			egt[i]:set(u16(data, 2 * i - 1, 1))
		end
	end,
	-- Temperatures d'echappement, cylindre 4 et collecteur, 20 Hz
	[0x404] = function(data)
		egt[4]:set(u16(data, 1, 1))
		egt[5]:set(u16(data, 3, 1))
	end,
	-- Module chassis, 50 Hz : vitesse reelle et patinage. Le module ne l'envoie pas
	-- quand l'une des deux n'est pas sure.
	[0x302] = function(data)
		if s16(data, 3, 1) == nil then
			return
		end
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
	-- Module chassis, 100 Hz : surveillance des papillons. Etat sur les bits 0 et 1 :
	-- 0 demarrage, 1 active, 2 indisponible, 3 coupure.
	[0x305] = function(data)
		monitorStatus.age = 0
		monitorStatus.state = data[1] % 4
		monitorStatus.pedalTrackLost = bit(data[1], 4)
	end,
	-- PDM, etat : octet 1 bits 4-5 etat, octet 2 bit 7 defaut de la sortie 8
	-- (injecteurs du haut), octet 3 bit 5 coupe-circuit a inertie declenche,
	-- bit 6 niveau d'eau bas
	[0x502] = function(data)
		pdmStatus.state = math.floor(data[2] / 16) % 4
		pdmStatus.upperInjectorsFault = bit(data[3], 7)
		pdmStatus.inertiaTripped = bit(data[4], 5)
		pdmStatus.coolantLow = bit(data[4], 6)
	end,
}

-- Messages sans compteur (8 octets de donnees) : aucun de ceux que lit l'ECU
local noCounter = {}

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

canRxAdd(0x301)
canRxAdd(0x302)
canRxAdd(0x303)
canRxAdd(0x305)
canRxAdd(0x400)
canRxAdd(0x401)
canRxAdd(0x403)
canRxAdd(0x404)
canRxAdd(0x502)
