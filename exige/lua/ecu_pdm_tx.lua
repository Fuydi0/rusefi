-- Exige S1, ECU super-uaEFI : commandes envoyees au PDM (message 0x100, 50 Hz).
--
-- Suit la « Table des messages CAN » du document de pilotage du projet.
--
-- Pompe a essence : la boucle fermee de pression est celle de rusEFI (mode
-- « PWM pressure control » du module pompe, avec la table de commande de base,
-- le PID et la decharge). Aucune sortie de la carte n'est affectee a la pompe :
-- ce script lit la commande calculee par rusEFI et l'envoie au PDM, qui
-- pilote la pompe.
--
-- Ventilateurs et pompe a eau : commande selon la temperature d'eau, lue dans
-- les courbes de script « FanDuty », « Fan2Duty » et « WaterPumpDuty »
-- (pourcentage en fonction de la temperature). Une courbe absente vaut
-- « pas de commande » : le PDM applique alors son propre repli pour cette sortie.
--
-- Octets : 0 pompe a essence, 1 ventilateur 1, 2 ventilateur 2, 3 pompe a eau
-- (pourcentage x 2, 255 = pas de commande) ; 4 bits (0 moteur tourne,
-- 1 demande de pompe a essence, 2 demarrage autorise) ; 5 apres-refroidissement
-- restant (pas de 4 s) ; 7 compteur.
--
-- Demarrage autorise (decision D4) : embrayage enfonce et moteur pas encore lance.
-- Le PDM ne lance pas le demarreur sans ce bit tant que l'ECU parle.
-- Apres-refroidissement : contact coupe (etat 0 du PDM) et eau chaude, l'ECU demande
-- au PDM de garder pompe a eau et ventilateurs, pour une duree bornee.

local PDM_COMMAND_ID = 0x100
local NO_COMMAND = 255
local START_MAX_RPM = 450      -- au-dessus, le moteur tourne : plus de demarreur
local AFTERRUN_ON = 95         -- eau (C) au-dessus de laquelle on refroidit moteur arrete
local AFTERRUN_OFF = 88        -- eau (C) sous laquelle on arrete
local AFTERRUN_MAX_S = 300     -- duree maximale (le PDM a aussi son plafond)
local AFTERRUN_PERIOD_S = 0.02 -- appel 50 fois par seconde

local fanCurve = findCurveIndex("FanDuty")
local fan2Curve = findCurveIndex("Fan2Duty")
local waterPumpCurve = findCurveIndex("WaterPumpDuty")

local counter = 0

-- Pourcentage vers l'octet envoye : pas de 0,5 %, borne a 0..100 %
local function encodePercent(value)
	if value == nil then
		return NO_COMMAND
	end
	local encoded = math.floor(value * 2 + 0.5)
	if encoded < 0 then
		return 0
	end
	if encoded > 200 then
		return 200
	end
	return encoded
end

-- Commande lue dans une courbe selon la temperature d'eau.
-- Temperature d'eau perdue : refroidissement a fond, par securite.
local function coolingDuty(curveIndex)
	if curveIndex == nil then
		return nil
	end
	local clt = getSensor("CLT")
	if clt == nil then
		return 100
	end
	return curve(curveIndex, clt)
end

local afterRunLeft = nil       -- secondes restantes, nil : contact mis

-- Octet 5 : secondes restantes par pas de 4, 0 = rien a demander
local function afterRunRemaining(rpm)
	if pdmStatus == nil or pdmStatus.state ~= 0 or rpm > 0 then
		afterRunLeft = nil
		return 0
	end
	local clt = getSensor("CLT")
	if afterRunLeft == nil then
		-- Le contact vient d'etre coupe. Temperature perdue : on refroidit
		afterRunLeft = 0
		if clt == nil or clt > AFTERRUN_ON then
			afterRunLeft = AFTERRUN_MAX_S
		end
	elseif clt ~= nil and clt < AFTERRUN_OFF then
		afterRunLeft = 0
	end
	local remaining = math.ceil(afterRunLeft / 4)
	afterRunLeft = math.max(0, afterRunLeft - AFTERRUN_PERIOD_S)
	return remaining
end

function buildPdmCommand()
	local pumpRequested = getOutput("isFuelPumpOn") == 1
	local pumpDuty = 0
	if pumpRequested then
		pumpDuty = getOutput("fuelPumpDuty")
	end

	local rpm = getSensor("RPM") or 0
	local flags = 0
	if rpm > 0 then
		flags = flags + 1
	end
	if pumpRequested then
		flags = flags + 2
	end
	if rpm < START_MAX_RPM and getOutput("clutchDownState") == 1 then
		flags = flags + 4
	end

	counter = (counter + 1) % 256

	return {
		encodePercent(pumpDuty),
		encodePercent(coolingDuty(fanCurve)),
		encodePercent(coolingDuty(fan2Curve)),
		encodePercent(coolingDuty(waterPumpCurve)),
		flags,
		afterRunRemaining(rpm),
		0,
		counter,
	}
end

-- Appelee 50 fois par seconde par ecu_main.lua
function sendPdmCommand()
	txCan(1, PDM_COMMAND_ID, 0, buildPdmCommand())
end
