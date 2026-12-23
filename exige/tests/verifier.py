#!/usr/bin/env python3
"""Vérifie que la liste maîtresse des capteurs, le DBC et les scripts Lua de
l'ECU disent la même chose (correction 1.8 des audits).

- exige/capteurs.csv : copie du tableau « Répartition des capteurs » de l'onglet
  Architecture électronique du pilotage, qui est la liste maîtresse.
- exige/can/exige.dbc : messages CAN du projet.
- exige/lua/ecu_can_rx.lua : messages des autres boîtiers lus par le script de l'ECU.
- firmware/controllers/can/exige_pdm.h : numéros des messages échangés avec le PDM
  par le firmware.

Sans dépendance : python3 exige/tests/verifier.py (depuis la racine du dépôt).
Si cantools est installé, le DBC est aussi chargé par cantools.
Code de sortie 1 au premier écart trouvé, après la liste complète des écarts.
"""
import ast
import csv
import os
import re
import sys

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CSV = os.path.join(RACINE, "capteurs.csv")
DBC = os.path.join(RACINE, "can", "exige.dbc")
LUA_RX = os.path.join(RACINE, "lua", "ecu_can_rx.lua")
PDM_H = os.path.join(os.path.dirname(RACINE), "firmware", "controllers", "can", "exige_pdm.h")

ENTETE = ["Capteur", "Boîtier", "Entrée", "Message CAN", "Signaux DBC", "Pourquoi là"]

# Boîtier de la liste -> émetteur dans le DBC (None : lu par l'ECU, hors DBC)
EMETTEURS = {
    "ECU": None,
    "Module d'entrées moteur": "ENGINE_INPUTS",
    "Module châssis": "CHASSIS",
    "PDM": "PDM",
    "PDM et ECU": "PDM",
    "Enregistreur": "LOGGER",
    "Bus CAN": "KEYPAD",
}

# Signaux des modules qui ne sont pas des capteurs de la liste : valeurs
# calculées ou états des boîtiers.
HORS_LISTE = {
    "VehicleSpeed": "calculée par le module châssis à partir des roues",
    "WheelSlip": "calculé par le module châssis",
    "EngineTorque": "estimé par l'ECU",
    "ShiftEvent": "état de l'ECU",
    "AbsActive": "état du module ABS",
    "BrakeTcsActive": "état du module ABS",
    "AsrRequest": "demande du module ABS",
    "MsrRequest": "demande du module ABS",
    "AbsLamp": "état du module ABS",
    "TcsLamp": "état du module ABS",
    "BrakeFailLamp": "état du module ABS",
    "AbsLinkOk": "état de la liaison ABS",
    "AsrTarget": "demande du module ABS",
    "MsrTarget": "demande du module ABS",
    "RearToothCount": "réglage interne du module ABS",
    "MonitorState": "état de la surveillance des papillons",
    "MonitorCutCause": "état de la surveillance des papillons",
    "PedalTrackLost": "état de la surveillance des papillons",
    "ThrottleTrackLost": "état de la surveillance des papillons",
    "ClutchSensorLost": "état de la surveillance des papillons",
    "CutWireTestSent": "état de la surveillance des papillons",
    "MonitorLimit": "limite calculée par la surveillance des papillons",
    "AirboxState": "état du capteur vu par le module d'entrées moteur",
    "CrankcaseState": "état du capteur vu par le module d'entrées moteur",
    "DisaState": "état du capteur vu par le module d'entrées moteur",
    "FuelTempState": "état du capteur vu par le module d'entrées moteur",
    "OilTempState": "état du capteur vu par le module d'entrées moteur",
    "CoolantReturnTempState": "état du capteur vu par le module d'entrées moteur",
    "CoolantPressureState": "état du capteur vu par le module d'entrées moteur",
    "AmbientTempState": "état du capteur vu par le module d'entrées moteur",
    "GearboxOilTempState": "état du capteur vu par le module d'entrées moteur",
    "Egt1State": "état du capteur vu par le module d'entrées moteur",
    "Egt2State": "état du capteur vu par le module d'entrées moteur",
    "Egt3State": "état du capteur vu par le module d'entrées moteur",
    "Egt4State": "état du capteur vu par le module d'entrées moteur",
    "Egt5State": "état du capteur vu par le module d'entrées moteur",
    "BackPressureState": "état du capteur vu par le module d'entrées moteur",
    "SensorSupplyFault": "diagnostic du module d'entrées moteur",
    "BatteryTooLow": "diagnostic du module d'entrées moteur",
    "EngineInputsBoardTemp": "diagnostic du module d'entrées moteur",
    "FaultDefaultConfig": "diagnostic du PDM",
    "FaultConfigMemory": "diagnostic du PDM",
    "FaultAdc": "diagnostic du PDM",
    "FaultTempSensor": "diagnostic du PDM",
    "FaultUsb": "diagnostic du PDM",
    "FaultI2c": "diagnostic du PDM",
    "FaultCan": "diagnostic du PDM",
    "FaultVarMap": "diagnostic du PDM",
    "ResetCause": "diagnostic du PDM",
    "LoadSheddingLevel": "diagnostic du PDM",
    "StarterCommanded": "diagnostic du PDM",
    "CutWireTestSeen": "diagnostic du PDM",
    "SettingsModified": "diagnostic du PDM lui-même",
    "AfterRunEnd": "diagnostic du PDM",
    "VitalOutputTrips": "diagnostic du PDM",
    "OtherOutputTrips": "diagnostic du PDM",
    "WorstOutput": "diagnostic du PDM",
    "ConfigVersion": "diagnostic du PDM",
    "OutputsOn1to8": "état du PDM",
    "OutputsOn9to12": "état du PDM",
    "PdmState": "état du PDM",
    "AfterRunActive": "état du PDM",
    "ThrottleCutLatched": "état du PDM",
    "OutputsFault1to8": "état du PDM",
    "OutputsFault9to12": "état du PDM",
    "EcuSilent": "état du PDM",
    "WaterPumpLinSilent": "état du PDM",
    "WaterPumpSpeed": "rendu par la pompe à eau sur le LIN",
    "PdmTemperature": "température interne du PDM",
    "Recording": "état de l'enregistreur",
    "FilesClosed": "état de l'enregistreur",
    "CardMissingOrFull": "état de l'enregistreur",
}

ecarts = []


def ecart(texte):
    ecarts.append(texte)
    print("ÉCART : " + texte)


def lire_dbc(chemin):
    messages = {}
    courant = None
    re_bo = re.compile(r"^BO_ (\d+) (\w+): (\d+) (\w+)")
    re_sg = re.compile(r"^ SG_ (\w+) : (\d+)\|(\d+)@([01])([+-]) \(([^,]+),([^)]+)\)")
    with open(chemin, encoding="utf-8") as f:
        for ligne in f:
            m = re_bo.match(ligne)
            if m:
                courant = int(m.group(1))
                messages[courant] = {"nom": m.group(2), "emetteur": m.group(4), "signaux": {}}
                continue
            m = re_sg.match(ligne)
            if m and courant is not None:
                messages[courant]["signaux"][m.group(1)] = {
                    "debut": int(m.group(2)),
                    "longueur": int(m.group(3)),
                    "intel": m.group(4) == "1",
                    "signe": m.group(5) == "-",
                    "facteur": float(m.group(6)),
                }
            elif not ligne.startswith(" SG_"):
                courant = None if ligne.strip() == "" else courant
    return messages


def ids_de(champ):
    return [int(x.strip(), 16) for x in champ.split(",") if x.strip()]


def verifier_liste(messages):
    with open(CSV, encoding="utf-8", newline="") as f:
        lignes = list(csv.reader(f))
    if lignes[0] != ENTETE:
        ecart("en-tête de capteurs.csv inattendu : %s" % lignes[0])
        return set()
    cites = set()
    for n, (capteur, boitier, entree, message, signaux, _) in enumerate(lignes[1:], start=2):
        if boitier not in EMETTEURS:
            ecart("ligne %d (%s) : boîtier inconnu « %s »" % (n, capteur, boitier))
            continue
        emetteur = EMETTEURS[boitier]
        noms = [s.strip() for s in signaux.split(",") if s.strip()]
        if emetteur is None:
            if message or noms:
                ecart("ligne %d (%s) : lu par l'ECU, ne doit pas citer de message" % (n, capteur))
            continue
        if not message:
            if "(option)" not in capteur:
                ecart("ligne %d (%s) : lu par %s sans message CAN" % (n, capteur, boitier))
            continue
        ids = ids_de(message)
        trouves = {}
        for i in ids:
            if i not in messages:
                ecart("ligne %d (%s) : message 0x%03X absent du DBC" % (n, capteur, i))
                continue
            if messages[i]["emetteur"] != emetteur:
                ecart("ligne %d (%s) : 0x%03X est émis par %s, pas par %s"
                      % (n, capteur, i, messages[i]["emetteur"], emetteur))
            for s in messages[i]["signaux"]:
                trouves[s] = i
        if not noms:
            ecart("ligne %d (%s) : aucun signal DBC cité" % (n, capteur))
        for s in noms:
            if s not in trouves:
                ecart("ligne %d (%s) : signal %s absent de %s" % (n, capteur, s, message))
            else:
                cites.add((trouves[s], s))
    # Chaque signal des modules doit venir d'un capteur de la liste
    for i, m in sorted(messages.items()):
        if m["emetteur"] not in EMETTEURS.values() or m["emetteur"] is None:
            continue
        for s in m["signaux"]:
            if s == "Counter" or s in HORS_LISTE:
                continue
            if (i, s) not in cites:
                ecart("signal %s de 0x%03X (%s) cité par aucun capteur de la liste" % (s, i, m["emetteur"]))
    return cites


def evaluer(expr, variables):
    """Évalue une expression entière simple (+, -, *) sans exécuter de code."""
    def calc(noeud):
        if isinstance(noeud, ast.Expression):
            return calc(noeud.body)
        if isinstance(noeud, ast.Constant) and isinstance(noeud.value, (int, float)):
            return noeud.value
        if isinstance(noeud, ast.Name) and noeud.id in variables:
            return variables[noeud.id]
        if isinstance(noeud, ast.BinOp) and isinstance(noeud.op, (ast.Add, ast.Sub, ast.Mult)):
            a, b = calc(noeud.left), calc(noeud.right)
            if isinstance(noeud.op, ast.Add):
                return a + b
            if isinstance(noeud.op, ast.Sub):
                return a - b
            return a * b
        raise ValueError("expression non prise en charge : " + expr)
    return calc(ast.parse(expr.strip(), mode="eval"))


# Noms des capteurs Lua dont le signal DBC porte un autre nom
ALIAS = {
    "wheelslipratio": "wheelslip",
    "inertiatripped": "inertiaswitchtripped",
    "coolantlow": "coolantlevellow",
    "position": "clutchposition",
}

# Bit lu dans un signal de plusieurs bits (un bit par sortie du PDM)
BITS_DE_CHAMP = {
    "upperinjectorsfault": ("OutputsFault1to8", 7),   # sortie 8 : injecteurs du haut (D5)
}


def noms_capteurs(texte):
    """Variable Lua -> nom du capteur (ou préfixe pour un tableau indexé)."""
    simples = dict(re.findall(r'local (\w+) = newSensor\("([^"]+)"', texte))
    tableaux = {m.group(1): m.group(3) for m in re.finditer(
        r'(\w+)\[(\w+)\] = newSensor\("([^"]+)" \.\. \2\)', texte)}
    return simples, tableaux


def lectures(bloc, simples, tableaux):
    """Lectures (fonction, index, échelle, capteur) et bits (octet, bit, nom) d'un traitement Lua."""
    vues = []
    re_set = re.compile(r"(\w+)(?:\[([^\]]+)\])?:set\(.*?\b(u16|s16)\(data, ([^,]+), ([^)]+)\)")
    re_champ = re.compile(r"\w+\.(\w+) = (u16|s16)\(data, (\d+), ([^)]+)\)")
    re_bit = re.compile(r"\w+\.(\w+) = bit\(data\[(\d+)\], (\d+)\)")
    re_boucle = re.compile(r"for (\w+) = (\d+), (\d+) do(.*?)\n\t\tend", re.S)

    def capteur(var, index_expr, variables):
        if index_expr is None:
            return simples.get(var, var)
        return tableaux.get(var, var) + str(evaluer(index_expr, variables))

    reste = bloc
    for b in re_boucle.finditer(bloc):
        var, debut, fin, corps = b.group(1), int(b.group(2)), int(b.group(3)), b.group(4)
        for valeur in range(debut, fin + 1):
            for l in re_set.finditer(corps):
                v = {var: valeur}
                vues.append(("lecture", l.group(3), evaluer(l.group(4), v), float(l.group(5)),
                             capteur(l.group(1), l.group(2), v)))
        reste = reste.replace(b.group(0), "")
    for l in re_set.finditer(reste):
        vues.append(("lecture", l.group(3), evaluer(l.group(4), {}), float(l.group(5)),
                     capteur(l.group(1), l.group(2), {})))
    for l in re_champ.finditer(reste):
        vues.append(("lecture", l.group(2), int(l.group(3)), float(l.group(4)), l.group(1)))
    for l in re_bit.finditer(reste):
        vues.append(("bit", int(l.group(2)), int(l.group(3)), l.group(1)))
    return vues


def meme_nom(capteur, signal):
    c = capteur.lower()
    return ALIAS.get(c, c) == signal.lower()


def verifier_lua(messages):
    texte = open(LUA_RX, encoding="utf-8").read()
    simples, tableaux = noms_capteurs(texte)
    traitements = {int(m.group(1), 16): m.group(2) for m in re.finditer(
        r"\[(0x[0-9A-Fa-f]+)\] = function\(data\)(.*?)\n\tend,", texte, re.S)}
    abonnes = {int(x, 16) for x in re.findall(r"canRxAdd\((0x[0-9A-Fa-f]+)\)", texte)}
    m = re.search(r"local noCounter = \{([^}]*)\}", texte)
    sans_compteur = {int(x, 16) for x in re.findall(r"\[(0x[0-9A-Fa-f]+)\] = true", m.group(1))} if m else set()
    if not traitements:
        ecart("ecu_can_rx.lua : aucun traitement de message trouvé")
    if abonnes != set(traitements):
        ecart("ecu_can_rx.lua : canRxAdd %s et traitements %s diffèrent"
              % (sorted(hex(i) for i in abonnes), sorted(hex(i) for i in traitements)))
    for i, bloc in sorted(traitements.items()):
        if i not in messages:
            ecart("ecu_can_rx.lua lit 0x%03X, absent du DBC" % i)
            continue
        signaux = messages[i]["signaux"]
        a_compteur = "Counter" in signaux and signaux["Counter"]["debut"] == 56
        if (i in sans_compteur) == a_compteur:
            ecart("0x%03X : compteur %s dans le DBC, %s dans ecu_can_rx.lua"
                  % (i, "présent" if a_compteur else "absent", "ignoré" if i in sans_compteur else "attendu"))
        vues = lectures(bloc, simples, tableaux)
        if not vues:
            ecart("ecu_can_rx.lua : aucune lecture reconnue dans le traitement de 0x%03X" % i)
        for v in vues:
            if v[0] == "lecture":
                _, fonction, index, echelle, nom = v
                debut = (index - 1) * 8
                ok = [s for s, d in signaux.items() if d["debut"] == debut and d["longueur"] == 16
                      and d["signe"] == (fonction == "s16") and abs(d["facteur"] - echelle) < 1e-9
                      and meme_nom(nom, s)]
                if not ok:
                    ecart("ecu_can_rx.lua lit %s dans 0x%03X octets %d-%d (%s, échelle %g) : "
                          "le DBC n'y a pas ce signal" % (nom, i, index - 1, index, fonction, echelle))
            else:
                _, octet, b, nom = v
                debut = (octet - 1) * 8 + b
                ok = [s for s, d in signaux.items() if d["debut"] == debut and d["longueur"] == 1
                      and meme_nom(nom, s)]
                champ, rang = BITS_DE_CHAMP.get(nom.lower(), (None, None))
                if champ in signaux and signaux[champ]["debut"] + rang == debut:
                    ok.append(champ)
                if not ok:
                    ecart("ecu_can_rx.lua lit %s dans 0x%03X octet %d bit %d : le DBC n'y a pas ce signal"
                          % (nom, i, octet - 1, b))
    with open(PDM_H, encoding="utf-8") as f:
        numeros = dict(re.findall(r"EXIGE_PDM_(\w+)_ID = (0x[0-9A-Fa-f]+);", f.read()))
    for nom, emetteur in (("COMMAND", "ECU"), ("STATUS", "PDM")):
        i = int(numeros.get(nom, "0"), 16)
        if i not in messages or messages[i]["emetteur"] != emetteur:
            ecart("exige_pdm.h : EXIGE_PDM_%s_ID (0x%03X) absent du DBC ou pas émis par %s" % (nom, i, emetteur))
    return len(traitements)


def verifier_dbc(messages):
    for i, m in sorted(messages.items()):
        for s, d in m["signaux"].items():
            if not d["intel"]:
                ecart("0x%03X %s : octet fort d'abord, la table veut l'octet faible d'abord" % (i, s))
            if d["debut"] + d["longueur"] > 64:
                ecart("0x%03X %s : dépasse les 8 octets" % (i, s))
    # Correction 2.20 : chaque message dit ce que font les autres boîtiers s'il manque
    with open(DBC, encoding="utf-8") as f:
        replis = dict(re.findall(r'^BA_ "FallbackIfLost" BO_ (\d+) "([^"]*)"', f.read(), re.M))
    for i in sorted(messages):
        if not replis.get(str(i), "").strip():
            ecart("0x%03X : pas de repli écrit dans le DBC (attribut FallbackIfLost)" % i)
    try:
        import cantools
    except ImportError:
        print("cantools absent : chargement du DBC par cantools non fait")
        return
    cantools.database.load_file(DBC)
    print("DBC chargé par cantools")


def main():
    messages = lire_dbc(DBC)
    verifier_dbc(messages)
    cites = verifier_liste(messages)
    n = verifier_lua(messages)
    print("%d messages dans le DBC, %d signaux reliés à la liste des capteurs, %d messages lus par l'ECU"
          % (len(messages), len(cites), n))
    if ecarts:
        print("%d écart(s)" % len(ecarts))
        sys.exit(1)
    print("Liste des capteurs, DBC et scripts Lua concordent")


if __name__ == "__main__":
    main()
