# Projet Exige S1

Ce dossier regroupe ce qui est propre à la Lotus Exige S1 à moteur K-Series :
scripts Lua de l'ECU (super-uaEFI) et, plus tard, réglages de base.

- `lua/ecu_can_rx.lua` : réception des messages CAN des autres boîtiers
  (module d'entrées moteur, BCM), selon la table des messages CAN du projet.
  Testé par `unit_tests/tests/lua/test_lua_exige_can.cpp`.

Le firmware rusEFI ne charge pas la bibliothèque de base de Lua : `pcall`,
`pairs` et `ipairs` ne sont pas disponibles dans les scripts.
