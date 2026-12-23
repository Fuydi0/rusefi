#!/usr/bin/env python3
"""Teste les scripts de l'ECU assemblés comme dans la voiture (tous les fichiers, dans
l'ordre, avec ecu_main.lua), dans Lua 5.4 avec des imitations des fonctions de rusEFI :
passages de rapport, marche dégradée, valeurs invalides. La commande du PDM (0x100) vient
du firmware : unit_tests/tests/controllers/can/test_exige_pdm.cpp.

    pip install cantools ; apt install lua5.4
    python3 exige/tests/test_ecu.py
"""
import os
import subprocess
import tempfile
import unittest

import cantools

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DBC = cantools.database.load_file(os.path.join(RACINE, "can", "exige.dbc"))
FICHIERS = ["ecu_can_rx.lua", "ecu_shift.lua", "ecu_protect.lua", "ecu_abs.lua",
            "ecu_main.lua"]
LUA = os.environ.get("LUA", "lua5.4")

# pcall, pairs et ipairs n'existent pas dans rusEFI : on les retire ici aussi
MOCKS = r"""
sensors = { RPM = 0, AcceleratorPedal = 0, TPS1 = 0, AuxLinear1 = 50, AuxLinear2 = 50, CLT = 80 }
outputs = { etb1targetWithIdlePosition = 3 }
outputReads = 0
clutch = false
calibrations = { limpRpmLimit = 4500 }
published = {}
etb, etbCalls, fuelCut, shiftCut = 0, 0, false, false
function txCan(bus, id, ext, data) end
function canRxAdd(id) end
function setTickRate(r) end
function findSetting(name, default) return default end
function findCurveIndex(name) return nil end
function findTableIndex(name) return nil end
function getSensor(name) return sensors[name] end
function getOutput(name) outputReads = outputReads + 1 ; return outputs[name] end
function getDigital(i) if i == 0 then return clutch end end
function getCalibration(name) return calibrations[name] or 4294967295 end
function setEtbAdd(v) etb = v ; etbCalls = etbCalls + 1 end
function setTimingAdd(v) end
function setFuelDisabled(v) fuelCut = v end
function setTorqueReductionState(a) shiftCut = a end
Sensor = { new = function(name)
  return { setTimeout = function() end, set = function(self, v) published[name] = v + 0 end }
end }
local out = print
pcall, pairs, ipairs = nil, nil, nil
"""


class Voiture:
    """Accumule des pas Lua, les exécute et relit les valeurs demandées."""

    def __init__(self):
        self.pas = []
        self.compteur = 0

    def lua(self, code):
        self.pas.append(code)
        return self

    def trame(self, fid, **valeurs):
        msg = DBC.get_message_by_frame_id(fid)
        plein = {s.name: 0 for s in msg.signals}
        plein.update(valeurs)
        self.compteur = (self.compteur + 1) % 256
        if "Counter" in plein:
            plein["Counter"] = self.compteur
        data = msg.encode(plein, strict=False)
        return self.brut(fid, data)

    def brut(self, fid, data):
        return self.lua("onCanRx(1, %d, 8, {%s})" % (fid, ",".join(str(b) for b in data)))

    def tourne(self, n, surveillance=1):
        """n pas de 10 ms ; la surveillance des papillons parle à chaque pas si son état est donné."""
        for _ in range(n):
            if surveillance is not None:
                self.trame(0x305, MonitorState=surveillance)
            self.lua("onTick()")
        return self

    def lire(self, *expressions):
        code = MOCKS
        for nom in FICHIERS:
            with open(os.path.join(RACINE, "lua", nom), encoding="utf-8") as f:
                code += f.read() + "\n"
        code += "\n".join(self.pas) + "\n" + "\n".join("out(tostring(%s))" % e for e in expressions)
        with tempfile.NamedTemporaryFile("w", suffix=".lua", delete=False, encoding="utf-8") as f:
            f.write(code)
            chemin = f.name
        try:
            r = subprocess.run([LUA, chemin], capture_output=True, text=True)
        finally:
            os.unlink(chemin)
        if r.returncode:
            raise AssertionError(r.stderr)
        return r.stdout.split("\n")[:len(expressions)]


class Passage(unittest.TestCase):
    """Coup de gaz au rétrogradage et coupure au passage montant, levier lu à chaque pas."""

    def retrograde(self, contacteur=True, embrayage=100, pas=1):
        """3 -> 2 au freinage, 5 000 puis 4 000 tr/min ; embrayage = None : 0x301 muet."""
        v = Voiture().lua("clutch = %s; sensors.RPM = 5000" % str(contacteur).lower())
        for sel, eng, rpm in ((50, 90, 5000), (50, 50, 5000)) + ((10, 10, 4000),) * pas:
            v.lua("sensors.AuxLinear1, sensors.AuxLinear2, sensors.RPM = %d, %d, %d" % (sel, eng, rpm))
            if embrayage is not None:
                v.trame(0x301, ClutchPosition=embrayage)
            v.tourne(1)
        return v

    def test_coup_de_gaz_si_contacteur_et_position_sont_d_accord(self):
        self.assertEqual(float(self.retrograde().lire("etb")[0]), 30)
        for cas in (dict(contacteur=False), dict(embrayage=0), dict(embrayage=60), dict(embrayage=None)):
            self.assertEqual(float(self.retrograde(**cas).lire("etb")[0]), 0, cas)

    def test_position_invalide_pas_de_coup_de_gaz(self):
        v = Voiture().lua("clutch = true").brut(0x301, [0, 0, 0, 0, 0xFF, 0xFF, 0, 1])
        self.assertEqual(v.lire("clutchPedal.position", "clutchPedal.age"), ["nil", "0"])

    def test_coupure_bornee_a_une_demi_seconde(self):
        v = Voiture().lua("clutch = false; sensors.RPM = 6000; sensors.AcceleratorPedal = 90")
        v.lua("sensors.AuxLinear1, sensors.AuxLinear2 = 10, 10").tourne(1)
        v.lua("sensors.AuxLinear2 = 50").tourne(50)
        self.assertEqual(v.lire("shiftCut"), ["true"])
        self.assertEqual(v.tourne(1).lire("shiftCut"), ["false"])

    def test_aide_bornee_meme_pendant_un_coup_de_gaz(self):
        """Marche dégradée : la limite porte sur la somme, dans le même pas."""
        v = self.retrograde().lua("outputs.etb1targetWithIdlePosition = 10").tourne(1, surveillance=2)
        self.assertEqual(float(v.lire("etb")[0]), 20)


class MarcheDegradee(unittest.TestCase):
    PLEIN = "sensors.RPM = 6000; outputs.etb1targetWithIdlePosition = 90"

    def test_surveillance_active_aucune_limite(self):
        etb, coupe = Voiture().lua(self.PLEIN).tourne(20).lire("etb", "fuelCut")
        self.assertEqual((float(etb), coupe), (0, "false"))

    def test_surveillance_muette_ou_indisponible(self):
        for etat in (None, 2):
            v = Voiture().lua(self.PLEIN).tourne(20).tourne(12, surveillance=etat)
            etb, coupe = v.lire("etb", "fuelCut")
            self.assertEqual((float(etb), coupe), (-60, "true"), "papillon ramené à 30 %")

    def test_moteur_arrete_papillons_libres_pour_l_etalonnage(self):
        arret = "outputs.etb1targetWithIdlePosition = 100; sensors.RPM = "
        etb = lambda regime: float(Voiture().lua(arret + regime).tourne(12, surveillance=2).lire("etb")[0])
        self.assertEqual(etb("0"), 0)
        self.assertEqual(etb("1"), -70, "dès que le moteur tourne")
        self.assertEqual(etb("nil"), -70, "régime inconnu : on limite")

    def test_reprise_des_que_la_surveillance_revient(self):
        v = Voiture().lua(self.PLEIN).tourne(15, surveillance=None).tourne(2)
        self.assertEqual(v.lire("fuelCut"), ["false"])

    def test_injecteurs_du_haut_en_defaut(self):
        v = Voiture().lua(self.PLEIN).trame(0x502, PdmState=2, OutputsFault1to8=0x80).tourne(2)
        self.assertEqual(float(v.lire("etb")[0]), -60)
        v = Voiture().lua(self.PLEIN).trame(0x502, PdmState=2, OutputsFault1to8=0x40).tourne(2)
        self.assertEqual(float(v.lire("etb")[0]), 0)

    def test_eau_basse_limite_le_regime_sans_toucher_aux_papillons(self):
        v = Voiture().lua(self.PLEIN).trame(0x502, PdmState=2, CoolantLevelLow=1).tourne(2)
        etb, coupe = v.lire("etb", "fuelCut")
        self.assertEqual((float(etb), coupe), (0, "true"))

    def test_limite_de_regime_reglable(self):
        for reglage, regime, coupe in (("4500", 4400, "false"), ("4000", 4400, "true"),
                                       ("nil", 4400, "false"), ("nil", 4600, "true"), ("0", 4400, "false")):
            v = Voiture().lua("calibrations.limpRpmLimit = %s; sensors.RPM = %d" % (reglage, regime))
            v.trame(0x502, PdmState=2, CoolantLevelLow=1).tourne(2)
            self.assertEqual(v.lire("fuelCut"), [coupe], (reglage, regime))

    def test_lecture_couteuse_une_fois_par_pas_et_seulement_en_marche_degradee(self):
        v = Voiture().lua(self.PLEIN)
        self.assertEqual(v.tourne(20).lua("n = outputReads").tourne(10, surveillance=2).lire("n", "outputReads"),
                         ["0", "10"])

    def test_cible_illisible_le_regime_reste_limite(self):
        """getOutput rend un grand nombre quand le nom n'existe pas dans le firmware."""
        v = Voiture().lua(self.PLEIN + "; outputs.etb1targetWithIdlePosition = 4294967295")
        etb, coupe = v.tourne(12, surveillance=2).lire("etb", "fuelCut")
        self.assertEqual((float(etb), coupe), (0, "true"))


class MesuresHorsLimites(unittest.TestCase):
    """Échappement, huile, pression d'essence : même marche dégradée, cause dans 0x101."""
    PLEIN = ("sensors.RPM = 6000; sensors.TPS1 = 90; sensors.AcceleratorPedal = 90; "
             "outputs.etb1targetWithIdlePosition = 90; sensors.FuelPressureInjector = 400; "
             "sensors.OilTemperature = 110; for i = 1, 5 do sensors['EGT' .. i] = 800 end")
    LU = ("etb", "fuelCut", "limitCauses")

    def etat(self, v):
        etb, coupe, causes = v.lire(*self.LU)
        return float(etb), coupe, int(causes)

    def test_valeurs_normales_aucune_limite(self):
        self.assertEqual(self.etat(Voiture().lua(self.PLEIN).tourne(300)), (0, "false", 0))

    def test_chaque_mesure_declenche_apres_son_delai(self):
        for mesure, valeur, pas, cause in (("EGT1", 901, 100, 8), ("EGT5", 901, 100, 8),
                                           ("OilTemperature", 141, 200, 16), ("FuelPressureInjector", 319, 50, 32)):
            v = lambda n: Voiture().lua(self.PLEIN).lua("sensors.%s = %d" % (mesure, valeur)).tourne(n)
            self.assertEqual(self.etat(v(pas - 1)), (0, "false", 0), mesure)
            self.assertEqual(self.etat(v(pas)), (-60, "true", cause), mesure)

    def test_pointe_breve_ignoree(self):
        v = Voiture().lua(self.PLEIN)
        for _ in range(5):
            v.lua("sensors.EGT2 = 950").tourne(80).lua("sensors.EGT2 = 890").tourne(20)
        self.assertEqual(self.etat(v)[2], 0)

    def chaud(self):
        return Voiture().lua(self.PLEIN).lua("sensors.EGT3 = 950").tourne(100)

    def test_pleine_puissance_rendue_pedale_levee_seulement(self):
        v = self.chaud().lua("sensors.EGT3 = 700").tourne(50)
        self.assertEqual(self.etat(v)[2], 8, "refroidi, pied encore dessus")
        v.lua("sensors.AcceleratorPedal = 0").tourne(10)
        self.assertEqual(self.etat(v)[2], 0)
        v = self.chaud().lua("sensors.EGT3 = 870; sensors.AcceleratorPedal = 0").tourne(50)
        self.assertEqual(self.etat(v)[2], 8, "pas assez refroidi")

    def test_capteur_perdu_ne_declenche_ni_ne_libere(self):
        v = self.chaud().lua("sensors.EGT3 = nil; sensors.AcceleratorPedal = 0").tourne(50)
        self.assertEqual(self.etat(v)[2], 8, "thermocouple fondu")
        v.lua("sensors.RPM = 0").tourne(10)
        self.assertEqual(self.etat(v), (0, "false", 0), "libéré à l'arrêt du moteur")
        perdus = "sensors.OilTemperature, sensors.FuelPressureInjector, sensors.EGT1 = nil, nil, nil"
        self.assertEqual(self.etat(Voiture().lua(self.PLEIN).lua(perdus).tourne(300)), (0, "false", 0))

    def test_pression_d_essence_tenue_jusqu_a_l_arret(self):
        v = Voiture().lua(self.PLEIN).lua("sensors.FuelPressureInjector = 250").tourne(50)
        v.lua("sensors.FuelPressureInjector = 400; sensors.AcceleratorPedal = 0; sensors.TPS1 = 2").tourne(100)
        self.assertEqual(self.etat(v)[2], 32)
        self.assertEqual(self.etat(v.lua("sensors.RPM = 0").tourne(10))[2], 0)

    def test_pression_d_essence_pas_jugee_a_faible_charge_ni_au_demarreur(self):
        for cas in ("sensors.TPS1 = 30", "sensors.RPM = 250"):
            v = Voiture().lua(self.PLEIN).lua("sensors.FuelPressureInjector = 100; " + cas).tourne(200)
            self.assertEqual(self.etat(v)[2], 0, cas)

    def test_causes_additionnees_et_envoyees(self):
        v = self.chaud().trame(0x502, PdmState=2, CoolantLevelLow=1).tourne(12, surveillance=2)
        octets = v.lire(*("buildChassisCommand()[%d]" % i for i in range(1, 9)))
        vu = DBC.decode_message(0x101, bytes(int(float(o)) for o in octets))
        actives = {n for n, valeur in vu.items() if n.startswith("Limit") and valeur}
        self.assertEqual(actives, {"LimitMonitor", "LimitCoolantLow", "LimitEgt"})


class FreinMoteurAbs(unittest.TestCase):
    def test_aide_tenue_et_bornee(self):
        """rusEFI oublie l'ajout du script au bout de 0,2 s : il doit être renouvelé."""
        v = Voiture()
        for _ in range(30):
            v.trame(0x303, MsrRequest=1, MsrTarget=60, AbsLinkOk=1).tourne(1)
        v.lua("avant = etbCalls").trame(0x303, MsrRequest=1, MsrTarget=60).tourne(1)
        etb, appels = v.lire("etb", "etbCalls - avant")
        self.assertEqual(float(etb), 8, "sous la limite pied levé de la surveillance (18 %)")
        self.assertGreaterEqual(int(appels), 1)


class ValeursInvalides(unittest.TestCase):
    def test_valeur_invalide_non_publiee(self):
        v = Voiture().brut(0x403, [0xFF, 0xFF, 0x5C, 3, 0x66, 3, 0, 1]).brut(0x404, [0x70, 3, 0x84, 3, 0, 0, 0, 1])
        self.assertEqual(v.lire("published.EGT1", "published.EGT2", "published.EGT4", "published.EGT5"),
                         ["nil", "860", "880", "900"])

    def test_pression_de_boite_a_air_impossible_refusee(self):
        """Fausse, elle fausserait l'essence ; refusée, l'ECU prend la pression atmosphérique."""
        for baro, kpa, publiee in (("101", 103.5, True), ("101", 98, True), ("101", 85, False), ("101", 112, False),
                                   ("84", 86, True), ("nil", 101, True), ("nil", 60, False), ("nil", 115, False)):
            v = Voiture().lua("sensors.BarometricPressure = " + baro).trame(0x400, AirboxPressure=kpa)
            vue = v.lire("published.AirboxPressure")[0]
            self.assertEqual(vue != "nil", publiee, "%s kPa, atmosphère %s" % (kpa, baro))
        self.assertEqual(Voiture().brut(0x400, [0xFF, 0xFF, 0, 0, 0, 0, 0, 1]).lire("published.AirboxPressure"), ["nil"])

    def test_patinage_invalide_ni_vitesse_ni_patinage(self):
        v = Voiture().brut(0x302, [0x10, 0x27, 0xFF, 0x7F, 0, 0, 0, 1])
        self.assertEqual(v.lire("published.VehicleSpeed", "published.WheelSlipRatio"), ["nil", "nil"])

    def test_vitesse_et_patinage_valides(self):
        v = Voiture().trame(0x302, VehicleSpeed=100, WheelSlip=10)
        vitesse, patinage = v.lire("published.VehicleSpeed", "published.WheelSlipRatio")
        self.assertAlmostEqual(float(vitesse), 100)
        self.assertAlmostEqual(float(patinage), 1.1)


class Taille(unittest.TestCase):
    def test_tient_dans_le_reglage(self):
        total = sum(os.path.getsize(os.path.join(RACINE, "lua", n)) for n in FICHIERS)
        self.assertLess(total, 25000, "LUA_SCRIPT_SIZE de la super-uaEFI")


if __name__ == "__main__":
    unittest.main(verbosity=2)
