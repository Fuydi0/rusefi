-- Exige S1, ECU super-uaEFI : boucle principale du script.
--
-- rusEFI n'appelle qu'une seule fonction onTick : ce fichier, place en dernier,
-- appelle les autres parties 100 fois par seconde, dans cet ordre :
--   lecture des valeurs de l'ECU, une seule fois pour tous (ecu_can_rx.lua)
--   levier, talon-pointe et coupure (ecu_shift.lua)
--   protections, niveau d'eau bas et marche degradee (ecu_protect.lua)
--   liaison ABS, frein moteur, commande des papillons, message 0x101 (ecu_abs.lua)
-- La reception CAN (ecu_can_rx.lua) passe par onCanRx, appelee a chaque trame.
-- La trame de vie de l'ECU vers le PDM (0x100) ne vient pas du script : le firmware
-- l'envoie lui-meme (exige_pdm.cpp), une erreur de script ne l'arrete donc pas.

setTickRate(100)

function onTick()
	readInputs()
	updateShift()
	updateProtection()
	updateAbs()
end
