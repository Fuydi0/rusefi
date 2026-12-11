# Projet Exige S1

Ce dossier regroupe ce qui est propre à la Lotus Exige S1 à moteur K-Series :
scripts Lua de l'ECU (super-uaEFI) et, plus tard, réglages de base.

- `lua/ecu_can_rx.lua` : réception des messages CAN des autres boîtiers
  (module d'entrées moteur, BCM), selon la table des messages CAN du projet.
  Testé par `unit_tests/tests/lua/test_lua_exige_can.cpp`.
- `lua/ecu_pdm_tx.lua` : commandes envoyées au PDM (pompe à essence,
  ventilateurs, pompe à eau). La boucle fermée de pression d'essence est celle
  de rusEFI (mode « PWM pressure control », sans sortie affectée sur la carte).
  Testé par `unit_tests/tests/lua/test_lua_exige_pdm.cpp`.

- `lua/ecu_shift.lua` : levier de vitesses 2 axes, talon-pointe automatique
  et coupure au passage montant. Testé par
  `unit_tests/tests/lua/test_lua_exige_shift.cpp`.
- `lua/ecu_protect.lua` : limitation de régime par coupure d'injection quand
  le PDM signale un niveau d'eau bas (message 0x502). Testé par
  `unit_tests/tests/lua/test_lua_exige_shift.cpp`.
- `lua/ecu_main.lua` : boucle principale (`onTick`), qui appelle les autres
  parties à leur fréquence.

- `can/exige.dbc` : description des messages CAN du projet au format DBC,
  lisible par les enregistreurs et les outils d'analyse (SavvyCAN, cantools…).
  La diffusion standard de rusEFI (0x200 à 0x20B) est décrite dans
  `firmware/controllers/can/rusEFI_CAN_verbose.dbc`. Vérification rapide :
  `python3 -c "import cantools; cantools.database.load_file('exige/can/exige.dbc')"`.

Le script Lua de l'ECU est la mise bout à bout de ces fichiers, dans cet ordre,
`ecu_main.lua` en dernier.

Les 8 réglages de script (`findSetting`) sont tous pris par le levier.

Le firmware rusEFI ne charge pas la bibliothèque de base de Lua : `pcall`,
`pairs` et `ipairs` ne sont pas disponibles dans les scripts.
