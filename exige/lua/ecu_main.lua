-- Exige S1, ECU super-uaEFI : boucle principale du script.
--
-- rusEFI n'appelle qu'une seule fonction onTick : ce fichier, place en dernier,
-- cadence les autres parties.
--    50 Hz : commandes au PDM, message 0x100 (ecu_pdm_tx.lua), en premier : c'est la
--             trame de vie de l'ECU, elle part a heure fixe
--   100 Hz : levier, talon-pointe et coupure (ecu_shift.lua)
--   100 Hz : protections, niveau d'eau bas (ecu_protect.lua)
--   100 Hz : liaison ABS, frein moteur, message 0x101 (ecu_abs.lua)
-- La reception CAN (ecu_can_rx.lua) passe par onCanRx, appelee a chaque trame.

setTickRate(100)

local tick = 0

function onTick()
	tick = tick + 1
	if tick % 2 == 0 then
		sendPdmCommand()
	end
	updateShift()
	updateProtection()
	updateAbs()
end
