-- Exige S1, ECU super-uaEFI : protections commandees par l'etat des autres boitiers.
--
-- Niveau d'eau bas (decision du projet : alerte + limitation de regime, la
-- pompe a eau continue). Le PDM lit le detecteur et le signale dans le message
-- 0x502 ; l'alerte au pilote vient de l'enregistreur, qui lit le meme message.
-- Ici, l'ECU limite le regime en coupant l'injection au-dessus de la limite,
-- comme le limiteur de rusEFI : couper l'essence plutot que l'etincelle evite
-- d'envoyer de l'essence imbrulee dans l'echappement.
--
-- Les 8 reglages de script sont pris par le levier : la limite se change ici.
local lowCoolantRpm = 4500
-- Ecart de reprise, pour ne pas couper et reprendre a chaque tour
local lowCoolantHysteresis = 200

local coolantCut = false

function updateProtection()
	if not pdmStatus.coolantLow then
		coolantCut = false
	else
		local rpm = getSensor("RPM") or 0
		if rpm > lowCoolantRpm then
			coolantCut = true
		elseif rpm < lowCoolantRpm - lowCoolantHysteresis then
			coolantCut = false
		end
	end
	setFuelDisabled(coolantCut)
end
