-- Exige S1, ECU super-uaEFI : liaison avec le module ABS (bloc MK60E5, logiciel GT3),
-- par l'intermediaire du module chassis.
--
-- 1. Frein moteur (MSR) : quand l'ABS voit les roues arriere freinees par le moteur
--    (lacher brutal, retrogradage), il demande une hausse de couple (message 0x303,
--    MsrTarget en % du couple maximal). On l'applique en ouvrant un peu les papillons,
--    pied leve seulement. C'est le « controle du frein moteur » des motos de course.
-- 2. Baisse de couple (ASR) : utilisee seulement si l'antipatinage du bloc est regle
--    pour demander du couple (TCS_MODE 1 ou 2 dans le module chassis). Par defaut
--    l'antipatinage est celui de rusEFI (tables patinage x vitesse, via 0x302) et ce
--    chemin reste inactif.
-- 3. Message 0x101 au module chassis : couple estime (% du maximum) et evenement de
--    passage de rapport (1 montee, 2 descente), que le module chassis transmet a l'ABS.
--    Octet 3 : causes de limitation (limitCauses, ecu_protect.lua), pour l'enregistreur.
--
-- Les deux usages du papillon (coup de gaz de ecu_shift.lua et MSR) passent par une
-- seule valeur : ce fichier remplace setEtbAdd par une version qui additionne les deux.
-- A placer apres ecu_shift.lua et avant ecu_main.lua.
-- Les etats de l'ABS sont lus par ecu_can_rx.lua (table absStatus, message 0x303).

-- Reglages (pas de findSetting libre : les 8 sont pris par le levier)
local MSR_ETB_PER_PCT = 0.3   -- ouverture ajoutee (%) par % de couple demande
-- Ouverture ajoutee maximale (%). Avec le ralenti, elle doit rester sous la limite pied
-- leve de la surveillance des papillons (fLimiteRepos, 18 %, module chassis), sinon
-- celle-ci couperait le moteur pendant une aide normale.
local MSR_ETB_MAX = 8
local MSR_PEDAL_MAX = 5       -- MSR seulement pied leve (pedale < 5 %)
local ASR_TIMING_PER_PCT = 0.2 -- retrait d'avance (deg) par % de couple a retirer
local ASR_TIMING_MAX = 15
local SHIFT_EVENT_TICKS = 5   -- duree de l'evenement de rapport dans 0x101 (pas de 10 ms)
local ABS_TIMEOUT_TICKS = 10  -- 0x303 plus vieux que 100 ms : ignore

local ECU_CHASSIS_ID = 0x101


local rawSetEtbAdd = setEtbAdd
local shiftEtbAdd = 0
local msrEtbAdd = 0

-- Marche degradee (throttleCap, ecu_protect.lua) : on retire ce qui depasse. La cible
-- lue est celle de la pedale et du ralenti, avant l'ajout du script. getOutput est couteux :
-- une seule lecture par pas, et seulement dans cette marche.
local function applyEtbAdd()
	local add = shiftEtbAdd + msrEtbAdd
	if throttleCap ~= nil then
		local target = getOutput("etb1targetWithIdlePosition")
		if target ~= nil and target >= 0 and target <= 100 and target + add > throttleCap then
			add = throttleCap - target
		end
	end
	rawSetEtbAdd(add)
end

-- ecu_shift.lua appelle setEtbAdd pour son coup de gaz : on garde sa part, updateAbs
-- l'applique a la fin du meme pas
function setEtbAdd(value)
	if value > 0 and shiftEtbAdd == 0 then
		shiftEvent = 2   -- debut d'un coup de gaz = retrogradage
		shiftEventTicks = SHIFT_EVENT_TICKS
	end
	shiftEtbAdd = value
end

-- ecu_shift.lua demande la coupure au passage montant : on le signale a l'ABS
local rawSetTorqueReductionState = setTorqueReductionState
function setTorqueReductionState(active)
	if active then
		shiftEvent = 1
		shiftEventTicks = SHIFT_EVENT_TICKS
	end
	rawSetTorqueReductionState(active)
end

shiftEvent = 0
shiftEventTicks = 0

local torqueTable = findTableIndex("TorquePct")
local counter = 0

-- Couple estime en % du maximum : table de script « TorquePct » (regime x papillon)
-- si elle existe, sinon la position des papillons comme approximation.
function estimateTorquePct()
	local rpm = inputs.rpm or 0
	local tps = getSensor("TPS1") or 0
	local value = tps
	if torqueTable ~= nil then
		value = table3d(torqueTable, rpm, tps)
	end
	if value < 0 then
		value = 0
	elseif value > 100 then
		value = 100
	end
	return value
end

function buildChassisCommand()
	counter = (counter + 1) % 256
	local torque = math.floor(estimateTorquePct() * 2 + 0.5)
	return { torque, shiftEvent, limitCauses or 0, 0, 0, 0, 0, counter }
end

function updateAbs()
	local fresh = absStatus.age <= ABS_TIMEOUT_TICKS
	-- Pedale perdue : le script n'ouvre pas les papillons
	local pedal = inputs.pedal or 100

	-- Frein moteur
	local add = 0
	if fresh and absStatus.msrRequest and pedal < MSR_PEDAL_MAX then
		add = absStatus.msrTarget * MSR_ETB_PER_PCT
		if add > MSR_ETB_MAX then
			add = MSR_ETB_MAX
		end
	end
	msrEtbAdd = add
	-- A chaque pas : rusEFI oublie l'ajout du script s'il n'est pas renouvele en 0,2 s
	applyEtbAdd()

	-- Baisse de couple demandee par l'ABS (si son antipatinage moteur est actif)
	local retard = 0
	if fresh and absStatus.asrRequest then
		retard = (100 - absStatus.asrTarget) * ASR_TIMING_PER_PCT
		if retard > ASR_TIMING_MAX then
			retard = ASR_TIMING_MAX
		end
	end
	setTimingAdd(-retard)

	if shiftEventTicks > 0 then
		shiftEventTicks = shiftEventTicks - 1
		if shiftEventTicks == 0 then
			shiftEvent = 0
		end
	end

	txCan(1, ECU_CHASSIS_ID, 0, buildChassisCommand())
end
