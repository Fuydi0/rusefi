# Projet Exige S1

Ce dossier regroupe ce qui est propre à la Lotus Exige S1 à moteur K-Series :
scripts Lua de l'ECU (super-uaEFI) et, plus tard, réglages de base.

- `lua/ecu_can_rx.lua` : réception des messages CAN des autres boîtiers
  (module d'entrées moteur, module châssis, PDM), selon la table des messages CAN du projet. Une valeur
  annoncée invalide (0xFFFF, 0x7FFF) n'est pas publiée : le capteur arrive au bout de son délai de perte.
  Testé par `unit_tests/tests/lua/test_lua_exige_can.cpp`.
- `lua/ecu_pdm_tx.lua` : commandes envoyées au PDM (pompe à essence,
  ventilateurs, pompe à eau, autorisation du démarreur, après-refroidissement). La boucle fermée de pression d'essence est celle
  de rusEFI (mode « PWM pressure control », sans sortie affectée sur la carte).
  Testé par `unit_tests/tests/lua/test_lua_exige_pdm.cpp`.

- `lua/ecu_shift.lua` : levier de vitesses 2 axes, talon-pointe automatique
  et coupure au passage montant. Testé par
  `unit_tests/tests/lua/test_lua_exige_shift.cpp`.
- `lua/ecu_protect.lua` : limitation de régime par coupure d'injection quand
  le PDM signale un niveau d'eau bas (message 0x502). Marche dégradée, papillons bornés
  à 30 % et 4 500 tr/min, si la surveillance des papillons du module châssis (message 0x305)
  se tait ou s'annonce indisponible, ou si les injecteurs du haut sont en défaut. **Tant que
  le module châssis n'est pas branché, la voiture reste dans cette marche.** Testé par
  `unit_tests/tests/lua/test_lua_exige_shift.cpp`.
- `lua/ecu_abs.lua` : liaison avec le module ABS (bloc MK60E5, logiciel GT3) par le
  module châssis : frein moteur (hausse de couple MSR appliquée aux papillons, pied
  levé), baisse de couple ASR si l'antipatinage du bloc la demande, message 0x101
  (couple estimé, passage de rapport). Additionne le coup de gaz de `ecu_shift.lua`
  et le frein moteur dans une seule commande papillon. Testé par `tests/test_abs.py`
  (Lua 5.4 + cantools) et par le test commun de `test_lua_exige_shift.cpp`.
- `lua/ecu_main.lua` : boucle principale (`onTick`), qui appelle les autres
  parties à leur fréquence.

- `can/exige.dbc` : description des messages CAN du projet au format DBC,
  lisible par les enregistreurs et les outils d'analyse (SavvyCAN, cantools…).
  La diffusion standard de rusEFI (0x200 à 0x20B) est décrite dans
  `firmware/controllers/can/rusEFI_CAN_verbose.dbc`. Vérification rapide :
  `python3 -c "import cantools; cantools.database.load_file('exige/can/exige.dbc')"`.

- `capteurs.csv` : copie du tableau « Répartition des capteurs » de l'onglet
  Architecture électronique du pilotage, qui est la liste maîtresse des capteurs
  (correction 1.8 des audits). Pour chaque capteur : boîtier qui le lit, entrée,
  message CAN et signaux du DBC. Toute modification du tableau se reporte ici.
- `tests/test_ecu.py` : tous les scripts assemblés comme dans la voiture (démarreur,
  après-refroidissement, marche dégradée, valeurs invalides, taille totale).
- `tests/verifier.py` : vérifie que la liste, le DBC et les scripts Lua de l'ECU
  concordent (capteur lu par un module sans message, signal du DBC sans capteur,
  octet, échelle ou bit lu par `ecu_can_rx.lua` qui ne correspond pas au DBC,
  compteur, abonnements `canRxAdd`, message sans repli écrit : attribut `FallbackIfLost`
  du DBC). Sans dépendance :
  `python3 exige/tests/verifier.py`. Lancé par `.github/workflows/exige.yml` à
  chaque envoi qui touche `exige/`.

Le script Lua de l'ECU est la mise bout à bout de ces fichiers, dans cet ordre,
`ecu_main.lua` en dernier.

Les 8 réglages de script (`findSetting`) sont tous pris par le levier.

Le firmware rusEFI ne charge pas la bibliothèque de base de Lua : `pcall`,
`pairs` et `ipairs` ne sont pas disponibles dans les scripts.
