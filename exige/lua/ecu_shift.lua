-- Exige S1, ECU super-uaEFI : levier de vitesses 2 axes, talon-pointe
-- automatique et coupure au passage montant.
--
-- Capteurs : deux Bosch RPS-F au pied du levier, sur les entrees Bouton 1 et 2
-- de la carte, configures comme capteurs lineaires AuxLinear1 (axe de
-- selection, gauche-droite) et AuxLinear2 (axe d'engagement, avant-arriere),
-- en pourcentage de leur course.
--
-- Grille de la boite (5 vitesses + marche arriere) :
--      1   3   5
--      |   |   |
--      +---+---+    <- point mort
--      |   |   |
--      2   4   R
--
-- Talon-pointe : quand le pilote passe un rapport plus bas, embrayage enfonce,
-- l'ECU ouvre les papillons pour amener le moteur au regime du nouveau rapport :
-- regime au moment de quitter l'ancien rapport x rapport nouveau / rapport ancien.
-- L'ouverture est proportionnelle a l'ecart de regime, et s'arrete des que le
-- regime est atteint, que l'embrayage remonte, ou apres un delai maximum.
-- Ouvrir les papillons embrayage relache pousserait la voiture au freinage : le coup de
-- gaz demande donc deux avis concordants, le contacteur lu par l'ECU et la position de la
-- pedale mesuree par le module chassis (message 0x301). L'un manque ou contredit l'autre :
-- pas de coup de gaz, le pilote le fait lui-meme.
--
-- Passage montant sans lever le pied : quand le levier quitte un rapport
-- embrayage relache et pedale enfoncee, l'ECU demande la coupure breve de
-- rusEFI (« torque reduction », a regler dans le logiciel de reglage) jusqu'a
-- l'engagement du rapport suivant, 0,5 s au plus : rapport manque ou capteur de levier
-- bloque au point mort, le moteur revient. La coupure suivante attend qu'un rapport ait ete
-- engage.
--
-- Reglages (« script settings » du logiciel de reglage, valeurs par defaut ici) :
--   LeverSelLow, LeverSelHigh : limites des plans 1-2 / 3-4 / 5-R (%)
--   LeverEngFwd, LeverEngBack : seuils d'engagement avant / arriere (%)
--   BlipGain : ouverture ajoutee (%) par 100 tr/min d'ecart
--   BlipMax : ouverture ajoutee maximum (%)
--   BlipTicks : duree maximum du coup de gaz, en pas de 10 ms (updateShift est
--     appelee 100 fois par seconde par ecu_main.lua)
--   ShiftCutPedal : pedale minimum (%) pour la coupure au passage montant
-- Rapports de boite : courbe de script « GearRatio » (x = rapport 1 a 5).

local selLow = findSetting("LeverSelLow", 33)
local selHigh = findSetting("LeverSelHigh", 67)
local engFwd = findSetting("LeverEngFwd", 70)
local engBack = findSetting("LeverEngBack", 30)
local blipGain = findSetting("BlipGain", 1)
local blipMax = findSetting("BlipMax", 30)
local blipMaxTicks = findSetting("BlipTicks", 50)
local shiftCutPedal = findSetting("ShiftCutPedal", 80)

local ratioCurve = findCurveIndex("GearRatio")
-- Rapports par defaut d'une boite Rover PG1, a verifier sur la boite reelle
local defaultRatios = { 3.17, 1.84, 1.31, 1.03, 0.77 }

local REVERSE = -1

-- Pas de findSetting libre pour ceux-ci
local CUT_MAX_TICKS = 50         -- duree maximale de la coupure (pas de 10 ms)
local CLUTCH_PRESSED = 70        -- pedale d'embrayage enfoncee (%), comme fEmbrayageEnfonce
                                 -- du module chassis, qui surveille le coup de gaz
local CLUTCH_TIMEOUT_TICKS = 10  -- 0x301 plus vieux que 100 ms : position inconnue

local function gearRatio(gear)
	if ratioCurve ~= nil then
		return curve(ratioCurve, gear)
	end
	return defaultRatios[gear]
end

-- Position du levier : rapport engage, 0 au point mort, nil si un capteur est perdu
function decodeLever()
	local sel = getSensor("AuxLinear1")
	local eng = getSensor("AuxLinear2")
	if sel == nil or eng == nil then
		return nil
	end

	local plane = 2
	if sel < selLow then
		plane = 1
	elseif sel > selHigh then
		plane = 3
	end

	if eng > engFwd then
		return 2 * plane - 1
	elseif eng < engBack then
		if plane == 3 then
			return REVERSE
		end
		return 2 * plane
	end
	return 0
end

local lastGear = 0
local fromGear = 0
local rpmAtExit = 0
local blipTarget = 0
local blipTicksLeft = 0
local cutTicksLeft = 0

-- Vrai si le contacteur et la position de la pedale disent tous deux « enfonce »
local function clutchSurelyDown()
	return inputs.clutchDown and clutchPedal.age <= CLUTCH_TIMEOUT_TICKS
		and clutchPedal.position ~= nil and clutchPedal.position >= CLUTCH_PRESSED
end

local function stopBlip()
	if blipTicksLeft > 0 then
		blipTicksLeft = 0
		setEtbAdd(0)
	end
end

local function stopCut()
	if cutTicksLeft > 0 then
		cutTicksLeft = 0
		setTorqueReductionState(false)
	end
end

function updateShift()
	local gear = decodeLever()
	local rpm = inputs.rpm or 0
	-- Pedale d'accelerateur perdue : ni coupure ni coup de gaz
	local pedal = inputs.pedal
	local flatFoot = pedal ~= nil and pedal >= shiftCutPedal
	local footOff = pedal ~= nil and pedal < 5

	if gear == nil then
		-- Levier illisible : on ne fait rien de plus et on rend la main
		stopBlip()
		stopCut()
		return
	end

	if gear == 0 and lastGear > 0 then
		-- Le levier vient de quitter un rapport
		fromGear = lastGear
		rpmAtExit = rpm
		if not inputs.clutchDown and flatFoot then
			cutTicksLeft = CUT_MAX_TICKS
			setTorqueReductionState(true)
		end
	elseif gear ~= 0 or cutTicksLeft == 1 then
		stopCut()
	elseif cutTicksLeft > 0 then
		cutTicksLeft = cutTicksLeft - 1
	end

	if gear > 0 and gear ~= lastGear and fromGear > 0 then
		if gear < fromGear and clutchSurelyDown() and footOff and rpmAtExit > 1500 then
			blipTarget = rpmAtExit * gearRatio(gear) / gearRatio(fromGear)
			blipTicksLeft = blipMaxTicks
		end
		fromGear = 0
	end

	if blipTicksLeft > 0 then
		if rpm >= blipTarget or not clutchSurelyDown() then
			stopBlip()
		else
			local add = (blipTarget - rpm) / 100 * blipGain
			if add > blipMax then
				add = blipMax
			end
			setEtbAdd(add)
			blipTicksLeft = blipTicksLeft - 1
			if blipTicksLeft == 0 then
				setEtbAdd(0)
			end
		end
	end

	lastGear = gear
end
