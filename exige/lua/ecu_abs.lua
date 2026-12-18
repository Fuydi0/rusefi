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
--
-- Les deux usages du papillon (coup de gaz de ecu_shift.lua et MSR) passent par une
-- seule valeur : ce fichier remplace setEtbAdd par une version qui additionne les deux.
-- A placer apres ecu_shift.lua et avant ecu_main.lua.
-- Les etats de l'ABS sont lus par ecu_can_rx.lua (table absStatus, message 0x303).

-- Reglages (pas de findSetting libre : les 8 sont pris par le levier)
local MSR_ETB_PER_PCT = 0.3   -- ouverture ajoutee (%) par % de couple demande
local MSR_ETB_MAX = 15        -- ouverture ajoutee maximale (%)
local MSR_PEDAL_MAX = 5       -- MSR seulement pied leve (pedale < 5 %)
local ASR_TIMING_PER_PCT = 0.2 -- retrait d'avance (deg) par % de couple a retirer
local ASR_TIMING_MAX = 15
local SHIFT_EVENT_TICKS = 5   -- duree de l'evenement de rapport dans 0x101 (pas de 10 ms)
local ABS_TIMEOUT_TICKS = 10  -- 0x303 plus vieux que 100 ms : ignore

local ECU_CHASSIS_ID = 0x101


local rawSetEtbAdd = setEtbAdd
local shiftEtbAdd = 0
local msrEtbAdd = 0

local function applyEtbAdd()
	rawSetEtbAdd(shiftEtbAdd + msrEtbAdd)
end

-- ecu_shift.lua appelle setEtbAdd pour son coup de gaz : on garde sa part
function setEtbAdd(value)
	if value > 0 and shiftEtbAdd == 0 then
		shiftEvent = 2   -- debut d'un coup de gaz = retrogradage
		shiftEventTicks = SHIFT_EVENT_TICKS
	end
	shiftEtbAdd = value
	applyEtbAdd()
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
	local rpm = getSensor("RPM") or 0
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
	return { torque, shiftEvent, 0, 0, 0, 0, 0, counter }
end

function updateAbs()
	absStatus.age = absStatus.age + 1
	local fresh = absStatus.age <= ABS_TIMEOUT_TICKS
	local pedal = getSensor("AcceleratorPedal") or 0

	-- Frein moteur
	local add = 0
	if fresh and absStatus.msrRequest and pedal < MSR_PEDAL_MAX then
		add = absStatus.msrTarget * MSR_ETB_PER_PCT
		if add > MSR_ETB_MAX then
			add = MSR_ETB_MAX
		end
	end
	if add ~= msrEtbAdd then
		msrEtbAdd = add
		applyEtbAdd()
	end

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
