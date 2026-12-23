-- Exige S1, ECU super-uaEFI : protections commandees par l'etat des autres boitiers.
--
-- Niveau d'eau bas (decision du projet : alerte + limitation de regime, la
-- pompe a eau continue). Le PDM lit le detecteur et le signale dans le message
-- 0x502 ; l'alerte au pilote vient de l'enregistreur, qui lit le meme message.
-- Ici, l'ECU limite le regime en coupant l'injection au-dessus de la limite,
-- comme le limiteur de rusEFI : couper l'essence plutot que l'etincelle evite
-- d'envoyer de l'essence imbrulee dans l'echappement.
--
-- Marche degradee (decisions D2 et D5) : la voiture rentre, papillons et regime
-- limites, dans trois cas :
--   - la surveillance des papillons se tait depuis 100 ms ou s'annonce indisponible ;
--   - le PDM signale la rangee du haut des injecteurs en defaut (melange pauvre a
--     forte charge) ;
--   - une mesure sort de ses limites (table watches) : echappement ou huile trop chauds,
--     pression d'essence trop basse a forte charge. La pleine puissance ne revient jamais
--     sous le pied : il faut une valeur redevenue bonne ET la pedale levee. La pression
--     d'essence, elle, attend l'arret du moteur : une pompe fatiguee remonte des que
--     l'on roule doucement, et retomberait a chaque ligne droite.
-- L'ouverture est bornee par ecu_abs.lua, qui tient la commande des papillons.
-- Moteur arrete, elle ne l'est pas : le module chassis doit voir les papillons ouverts en
-- grand pour s'etalonner, et tant qu'il ne l'est pas il s'annonce indisponible.
--
-- Regime limite : reglage limpRpmLimit (page Limits, « Reduced performance RPM limit »),
-- relu a chaque pas. Absent ou hors de ces bornes : 4 500 tr/min.
local DEFAULT_LIMIT_RPM = 4500
local MIN_LIMIT_RPM = 1500
local MAX_LIMIT_RPM = 9000
-- Ecart de reprise, pour ne pas couper et reprendre a chaque tour
local limitHysteresis = 200

local limpThrottle = 30        -- ouverture maximale en marche degradee (%)
local monitorTimeoutTicks = 10 -- 0x305 plus vieux que 100 ms : surveillant muet

local rpmCut = false

-- Surveillance des mesures, 10 fois par seconde. Hors limite pendant count lectures de
-- suite : declenche. resume : valeur redevenue bonne (nil : arret du moteur seulement).
-- Capteur perdu : ne declenche pas, mais ne libere pas non plus (un thermocouple peut
-- fondre). cause : voir limitCauses.
local watches = {
	{ name = "OilTemperature", limit = 140, resume = 130, count = 20, cause = "oil" },
	{ name = "FuelPressureInjector", low = 320, count = 5, cause = "fuel" },
}
for i = 1, 5 do
	watches[i + 2] = { name = "EGT" .. i, limit = 900, resume = 850, count = 10, cause = "egt" }
end
-- La pression d'essence n'est jugee qu'a forte charge, demarrage passe (% et tr/min)
local FUEL_PRESSURE_MIN_TPS = 40
local FUEL_PRESSURE_MIN_RPM = 2000
local watchTicks = 0
local tripped = { egt = false, oil = false, fuel = false }

local function isBad(w, value)
	if value == nil then
		return false
	elseif w.low ~= nil then
		return value < w.low and (getSensor("TPS1") or 0) > FUEL_PRESSURE_MIN_TPS
			and (inputs.rpm or 0) > FUEL_PRESSURE_MIN_RPM
	end
	return value > w.limit
end

local function updateWatches()
	tripped.egt, tripped.oil, tripped.fuel = false, false, false
	local lifted = (inputs.pedal or 100) < 5
	for i = 1, #watches do
		local w = watches[i]
		local value = getSensor(w.name)
		w.seen = isBad(w, value) and (w.seen or 0) + 1 or 0
		if w.seen >= w.count then
			w.on = true
		elseif inputs.rpm == 0 or (lifted and value ~= nil and w.resume ~= nil and value < w.resume) then
			w.on = false
		end
		tripped[w.cause] = tripped[w.cause] or w.on == true
	end
end

-- Causes de limitation en cours, additionnees : 1 surveillance des papillons, 2 injecteurs du
-- haut, 4 niveau d'eau, 8 echappement, 16 huile chaude, 32 pression d'essence. Envoyees par
-- ecu_abs.lua dans le message 0x101.
limitCauses = 0

-- Ouverture maximale permise (%), nil si aucune limite. Lue par ecu_abs.lua.
throttleCap = nil

local function limpRpmLimit()
	local value = getCalibration("limpRpmLimit")
	if value == nil or value < MIN_LIMIT_RPM or value > MAX_LIMIT_RPM then
		return DEFAULT_LIMIT_RPM
	end
	return value
end

function updateProtection()
	local monitorOk = monitorStatus.age <= monitorTimeoutTicks and monitorStatus.state == 1
	local rpm = inputs.rpm
	watchTicks = watchTicks + 1
	if watchTicks >= 10 then
		watchTicks = 0
		updateWatches()
	end

	local causes = (tripped.egt and 8 or 0) + (tripped.oil and 16 or 0) + (tripped.fuel and 32 or 0)
	if rpm ~= 0 then
		causes = causes + (monitorOk and 0 or 1) + (pdmStatus.upperInjectorsFault and 2 or 0)
	end
	throttleCap = nil
	if causes ~= 0 then
		throttleCap = limpThrottle
	end
	if pdmStatus.coolantLow then
		causes = causes + 4
	end
	limitCauses = causes

	if causes == 0 then
		rpmCut = false
	else
		local limitRpm = limpRpmLimit()
		rpm = rpm or 0
		if rpm > limitRpm then
			rpmCut = true
		elseif rpm < limitRpm - limitHysteresis then
			rpmCut = false
		end
	end
	setFuelDisabled(rpmCut)
end
