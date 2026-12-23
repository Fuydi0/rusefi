# Projet Exige S1

Ce dossier regroupe ce qui est propre à la Lotus Exige S1 à moteur K-Series :
scripts Lua de l'ECU (super-uaEFI) et mode d'emploi du réglage de départ.

- `lua/ecu_can_rx.lua` : réception des messages CAN des autres boîtiers
  (module d'entrées moteur, module châssis, PDM), selon la table des messages CAN du projet. Une valeur
  annoncée invalide (0xFFFF, 0x7FFF) n'est pas publiée : le capteur arrive au bout de son délai de perte.
  Contient aussi `readInputs()`, qui lit une seule fois par pas de 10 ms le régime, la pédale et
  l'embrayage, pour que toutes les parties raisonnent sur le même instant.
  Testé par `unit_tests/tests/lua/test_lua_exige_can.cpp`.
- `lua/ecu_shift.lua` : levier de vitesses 2 axes, talon-pointe automatique
  et coupure au passage montant (0,5 s au plus). Le coup de gaz demande deux avis concordants sur
  l'embrayage : le contacteur lu par l'ECU et la position mesurée par le module châssis
  (message 0x301, au moins 70 %, moins de 100 ms). Testé par
  `unit_tests/tests/lua/test_lua_exige_shift.cpp`.
- `lua/ecu_protect.lua` : limitation de régime par coupure d'injection quand
  le PDM signale un niveau d'eau bas (message 0x502). Marche dégradée, papillons bornés
  à 30 % et au régime du réglage `limpRpmLimit` (4 500 tr/min par défaut), si la surveillance des papillons du module châssis (message 0x305)
  se tait ou s'annonce indisponible, si les injecteurs du haut sont en défaut, ou si une mesure sort de
  ses limites (tableau « Mesures surveillées » ci-dessous). La cause part dans le message 0x101, pour
  l'enregistreur. **Tant que le module châssis n'est pas branché, la voiture reste dans cette marche.**
  Testé par `unit_tests/tests/lua/test_lua_exige_shift.cpp` et `tests/test_ecu.py`.
- `lua/ecu_abs.lua` : liaison avec le module ABS (bloc MK60E5, logiciel GT3) par le
  module châssis : frein moteur (hausse de couple MSR appliquée aux papillons, pied
  levé), baisse de couple ASR si l'antipatinage du bloc la demande, message 0x101
  (couple estimé, passage de rapport). Additionne le coup de gaz de `ecu_shift.lua`
  et le frein moteur dans une seule commande papillon. Testé par `tests/test_abs.py`
  (Lua 5.4 + cantools) et par le test commun de `test_lua_exige_shift.cpp`.
- `lua/ecu_main.lua` : boucle principale (`onTick`), qui appelle les autres
  parties 100 fois par seconde.

### Mesures surveillées par le script

| Mesure | Limite | Pendant | Pleine puissance rendue |
|---|---|---|---|
| Température d'échappement (4 cylindres et collecteur) | 900 °C | 1 s | Sous 850 °C et pédale levée |
| Température d'huile | 140 °C | 2 s | Sous 130 °C et pédale levée |
| Pression d'essence, au-dessus de 40 % de papillon et 2 000 tr/min | 320 kPa (cible 400) | 0,5 s | Moteur arrêté |

Un capteur perdu ne déclenche rien, mais ne libère pas non plus une limite déjà posée. Les valeurs sont dans la
table `watches` de `ecu_protect.lua`. Les 900 et 140 °C sont des choix prudents, faute de connaître la matière des
soupapes et l'huile utilisée. La pression d'huile, le mélange pauvre, l'eau chaude et le cliquetis sont surveillés par le
firmware lui-même, avec les limites du réglage de départ.

## Réglage de départ de l'ECU

`firmware/config/engines/exige_k18.cpp` contient tout le réglage de départ. Il sert au premier
démarrage et aux premiers passages au banc : ce n'est pas un réglage fini.

**Le charger** : dans TunerStudio, menu Controller, « Base Tunes », bouton « Exige K18 » ;
se reconnecter, puis coller le script Lua (la mise bout à bout décrite plus bas), enregistrer et redémarrer l'ECU.
Charger ce réglage efface celui qui est dans l'ECU, étalonnages compris.

**L'injection est coupée exprès.** Elle ne se rallume (ligne « Injection » des réglages d'injection)
qu'une fois l'avance contrôlée à la lampe stroboscopique.

D'où viennent les valeurs :

| Partie | Origine |
|---|---|
| Remplissage, pleine ouverture, 3 500 à 8 000 tr/min | Simulation du moteur (10 points) |
| Remplissage, tout le reste | Estimé par un calcul, à 3 % près au-dessus de 65 % de papillon, 10 % au-dessus de 30 %, 35 % fermé |
| Débit et temps morts des 8 injecteurs | Mesurés |
| Avance | Prudente, celle de l'essence ; à monter au banc |
| Richesse | 0,95 à faible charge, 0,85 à pleine charge |
| Régime maximal | 7 300 tr/min, celui de la distribution d'origine ; ne monter qu'avec des ressorts, des bielles et un carter prévus pour |
| Pression d'huile minimale | Valeurs du manuel, avec de la marge |
| Ralenti, départ à froid, enrichissements | Estimés |

### Contrôles avant le premier démarrage, dans l'ordre

1. **Sondes lambda** (une seule fois par carte, voir ci-dessous).
2. **Étalonner** la pédale, les papillons et les deux axes du levier. Vérifier chaque capteur contact mis :
   la pression collecteur doit lire la pression du jour, les températures celle du garage.
3. **Sorties une par une**, au menu « Bench Test » : chaque bobine et chaque injecteur sur le bon cylindre,
   **les deux rangées**, l'ordre d'allumage étant 1-3-4-2.
4. **Cible du vilebrequin** : au démarreur, sans injection, l'ECU doit afficher un régime stable. Si elle voit des dents
   sans jamais se synchroniser, le volant est l'autre modèle : choisir `TT_ROVER_K`, rien d'autre à changer
   (`docs/triggers/rover-k-series.md`).
5. **Avance à la lampe** : avance bloquée à 10° (« Timing Mode » fixe, « Fixed Timing » à 10), au démarreur ; corriger
   `globalTriggerAngleOffset` jusqu'à lire 10° sur la poulie, puis revenir à « Timing Mode » dynamique.
6. **Pression d'essence** : 4 bar, pompe commandée par le PDM. Mesurer la commande qu'elle demande et la
   reporter dans la table de base de la pompe (60 % partout au départ).
7. Rallumer l'injection et démarrer.

Tant que le module châssis n'est pas branché, le moteur reste limité à 30 % de papillon et 4 500 tr/min : c'est voulu.

### À mesurer ensuite, avant de compter dessus

- **Capteur de cliquetis** : bruit de fond par régime (`knockBaseNoise`) et niveau minimal d'un capteur vivant
  (`knockSensorMinLevel`). Avant ces mesures, la surveillance du capteur est sans effet.
- **Came** : le dessin de sa cible n'est pas connu. Tant qu'elle n'est pas reconnue, l'allumage reste en étincelle perdue
  et le moteur tourne quand même.
- **Bobines** : courant réel au temps de charge de 2,4 ms.
- **Contact de frein** (borne 16A) : pas affecté, l'entrée n'a pas de résistance de rappel et aucune fonction de l'ECU
  ne l'utilise aujourd'hui.
- **Corrections par la sonde** : coupées, pour que les erreurs de la table restent visibles.

Testé par `unit_tests/tests/test_exige_k18.cpp` : masse d'air et d'essence comparées à la simulation, marge des
deux rangées d'injecteurs sur toute la plage, limites, noms attendus par les scripts.

## Où sont les réglages de chaque boîtier

Un boîtier, un fichier, dans git. Ce fichier est la source : ce qui est réglé sur la voiture y revient, sinon une carte
remplacée ou un programme rechargé repart avec d'anciennes valeurs.

```
fichier dans git ──compiler ou charger──► boîtier ──réglé au banc ou en piste──► fichier dans git
```

| Boîtier | Fichier | Ce qu'il contient |
|---|---|---|
| ECU | `firmware/config/engines/exige_k18.cpp`, et la table `watches` de `lua/ecu_protect.lua` | Tout le réglage moteur ; limites surveillées par le script |
| PDM | exige-pdm, `firmware/boards/exige_pdm/reglages.h` | Limites de courant, délais, replis |
| Module châssis | exige-carte-can, `firmware/module-chassis/reglages.h` | Seuils du surveillant des papillons, pneus, liaison ABS, étalonnages de départ |
| Module d'entrées moteur | exige-carte-can, `firmware/module-entrees/reglages.h` | Capteurs montés ou non, échelles |
| Enregistreur | exige-carte-can, `firmware/enregistreur/REGLAGES.TXT` | Sens de montage, courbe du flotteur : à copier sur la carte SD |

**Ramener un réglage dans git**

- **ECU et modules sous rusEFI** : après chaque séance, TunerStudio, « Save Tune As ». Ranger le fichier `.msq` dans
  `exige/reglages/`, sous le nom du boîtier (`ecu.msq`, `module-chassis.msq`, `module-entrees.msq`) : c'est la copie exacte
  de la voiture, étalonnages compris. À la connexion, TunerStudio montre les écarts entre le boîtier et le fichier ouvert.
  Une valeur jugée bonne se reporte aussi dans le fichier du tableau.
- **PDM** : reporter la valeur dans `reglages.h` et augmenter sa version. Tant que ce n'est pas fait, il l'annonce dans son
  message 0x503 (`SettingsModified`).
- **Enregistreur** : modifier `REGLAGES.TXT` dans git, puis le copier sur la carte SD.

## Sondes lambda : les mettre à la vitesse du bus

Les deux contrôleurs de sonde soudés sur la carte sont sur le même bus CAN que la voiture. Livrés, ils ne parlent
qu'à 500 kbit/s. Sur notre bus à 1 Mbit/s ils ne se contentent pas de se taire : ils prennent chaque message pour une
erreur, le signalent, et gênent tout le monde.

L'ECU sait les reprogrammer elle-même à 1 Mbit/s, sans outil :

1. **Au banc, la carte seule** : débrancher les autres modules du CAN ; le bus garde une résistance de fin de ligne.
2. Alimenter la carte, moteur arrêté, réglage de départ chargé.
3. TunerStudio, « rusEFI Wideband Tools », bouton « Update to 2026-01 Firmware ». Les deux contrôleurs sont faits ensemble,
   quel que soit le numéro choisi.
4. « Ping/Get FW version » pour chacun des deux numéros : ils doivent répondre.

En cas d'échec, couper l'alimentation, la remettre et recommencer : le chargeur des contrôleurs reste intact.

Deux limites à connaître :

- À la mise sous tension, le chargeur des contrôleurs écoute 0,8 s à 500 kbit/s. Il peut gâcher quelques messages au tout début
  avant de se faire discret. Tous nos modules se remettent seuls d'une telle perturbation.
- Ces contrôleurs n'ont pas de quartz. Le réglage choisi accepte environ 2 % d'écart d'horloge ; à contrôler au banc,
  carte chaude, avec la commande `caninfo` de la console (nombre d'erreurs).

Code : `firmware/controllers/can/wideband_update.h`, testé par `unit_tests/tests/test_wideband_update.cpp`.

## Ce qui est dans le firmware et plus dans les scripts

- **Commande du PDM** (message 0x100, 50 Hz : pompe à essence, ventilateurs, pompe à eau,
  autorisation du démarreur, après-refroidissement) :
  `firmware/controllers/can/exige_pdm.cpp`. C'est aussi la trame de vie de l'ECU : une erreur
  ou un rechargement de script ne l'arrête pas. Active si le réglage « Exige PDM command (0x100) »
  (`exigePdmCanEnabled`) est sur oui ; il est sur non par défaut, car le même firmware sert de base
  aux autres modules. Les commandes de refroidissement viennent des courbes de script nommées
  `FanDuty`, `Fan2Duty` et `WaterPumpDuty`. Testée par
  `unit_tests/tests/controllers/can/test_exige_pdm.cpp`. Avec ce réglage, la sortie « pompe à essence »
  de l'ECU devient le fil de secours : allumée en continu tant que la pompe est demandée, sans hachage.
- **Capteur de papillon perdu** : le moteur continue sur la pression d'air du collecteur, régime
  limité (`alphaNMapFallbackVe`, `alphaNMapFallbackRpmLimit`).
- **Capteur de pression collecteur perdu** : au ralenti, l'ECU repasse sur la table de remplissage principale, lue par
  les papillons.
- **Capteur d'éthanol perdu** : l'essence reste calculée avec la dernière teneur mesurée, sinon avec
  `flexFallbackEthanol`. L'avance, elle, perd sa part due à l'éthanol : la table d'avance de base
  doit donc être celle de l'essence.

Ces deux replis valent 0 (coupés) par défaut ; le réglage de départ les active.
Détails : `docs/AI/fueling_system.md`, « Sensor loss fallbacks ».

## Autres fichiers

- `can/exige.dbc` : description des messages CAN du projet au format DBC,
  lisible par les enregistreurs et les outils d'analyse (SavvyCAN, cantools…).
  La diffusion standard de rusEFI (0x200 à 0x20B) est décrite dans
  `firmware/controllers/can/rusEFI_CAN_verbose.dbc`. Vérification rapide :
  `python3 -c "import cantools; cantools.database.load_file('exige/can/exige.dbc')"`.

- `capteurs.csv` : copie du tableau « Répartition des capteurs » de l'onglet
  Architecture électronique du pilotage, qui est la liste maîtresse des capteurs
  (correction 1.8 des audits). Pour chaque capteur : boîtier qui le lit, entrée,
  message CAN et signaux du DBC. Toute modification du tableau se reporte ici.
- `tests/test_ecu.py` : tous les scripts assemblés comme dans la voiture (passages de
  rapport, marche dégradée, valeurs invalides, taille totale).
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
