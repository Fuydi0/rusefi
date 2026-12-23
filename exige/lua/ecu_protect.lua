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
-- limites, dans deux cas :
--   - la surveillance des papillons se tait depuis 100 ms ou s'annonce indisponible ;
--   - le PDM signale la rangee du haut des injecteurs en defaut (melange pauvre a
--     forte charge).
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
	throttleCap = nil
	local rpm = inputs.rpm
	if rpm ~= 0 and (not monitorOk or pdmStatus.upperInjectorsFault) then
		throttleCap = limpThrottle
	end

	if throttleCap == nil and not pdmStatus.coolantLow then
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
