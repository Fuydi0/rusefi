#!/usr/bin/env python3
"""Teste les scripts de l'ECU assemblés comme dans la voiture (tous les fichiers, dans
l'ordre, avec ecu_main.lua), dans Lua 5.4 avec des imitations des fonctions de rusEFI :
autorisation du démarreur, après-refroidissement, marche dégradée, valeurs invalides.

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
FICHIERS = ["ecu_can_rx.lua", "ecu_pdm_tx.lua", "ecu_shift.lua", "ecu_protect.lua",
            "ecu_abs.lua", "ecu_main.lua"]
LUA = os.environ.get("LUA", "lua5.4")

# pcall, pairs et ipairs n'existent pas dans rusEFI : on les retire ici aussi
MOCKS = r"""
sensors = { RPM = 0, AcceleratorPedal = 0, TPS1 = 0, AuxLinear1 = 50, AuxLinear2 = 50, CLT = 80 }
outputs = { clutchDownState = 0, isFuelPumpOn = 0, fuelPumpDuty = 0, etb1targetWithIdlePosition = 3 }
published = {}
etb, etbCalls, fuelCut, frame100 = 0, 0, false, nil
function txCan(bus, id, ext, data) if id == 0x100 then frame100 = data end end
function canRxAdd(id) end
function setTickRate(r) end
function findSetting(name, default) return default end
function findCurveIndex(name) return nil end
function findTableIndex(name) return nil end
function getSensor(name) return sensors[name] end
function getOutput(name) return outputs[name] end
function setEtbAdd(v) etb = v ; etbCalls = etbCalls + 1 end
function setTimingAdd(v) end
function setFuelDisabled(v) fuelCut = v end
function setTorqueReductionState(a) end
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

    def commande_pdm(self):
        octets = self.lire(*["frame100[%d]" % i for i in range(1, 9)])
        return DBC.decode_message(0x100, bytes(int(float(o)) for o in octets), decode_choices=False)


class Demarreur(unittest.TestCase):
    def test_autorise_embrayage_enfonce_moteur_arrete_puis_lance(self):
        v = Voiture().lua("outputs.clutchDownState = 1").tourne(2)
        self.assertEqual(v.commande_pdm()["StartAllowed"], 1)
        v = Voiture().lua("outputs.clutchDownState = 1; sensors.RPM = 250").tourne(2)
        self.assertEqual(v.commande_pdm()["StartAllowed"], 1, "reste vrai pendant le lancement")
        self.assertEqual(v.commande_pdm()["EngineRunning"], 1)

    def test_refuse_moteur_tournant_ou_embrayage_relache(self):
        v = Voiture().lua("outputs.clutchDownState = 1; sensors.RPM = 900").tourne(2)
        self.assertEqual(v.commande_pdm()["StartAllowed"], 0)
        self.assertEqual(Voiture().tourne(2).commande_pdm()["StartAllowed"], 0)


class ApresRefroidissement(unittest.TestCase):
    def coupe(self, clt):
        return Voiture().lua("sensors.CLT = %s" % clt).trame(0x502, PdmState=0)

    def test_eau_chaude_contact_coupe(self):
        self.assertEqual(self.coupe(100).tourne(2).commande_pdm()["AfterRunRemaining"], 300)

    def test_eau_froide_rien(self):
        self.assertEqual(self.coupe(85).tourne(2).commande_pdm()["AfterRunRemaining"], 0)

    def test_temperature_perdue_on_refroidit(self):
        self.assertEqual(self.coupe("nil").tourne(2).commande_pdm()["AfterRunRemaining"], 300)

    def test_contact_mis_rien(self):
        v = Voiture().lua("sensors.CLT = 110").trame(0x502, PdmState=2).tourne(2)
        self.assertEqual(v.commande_pdm()["AfterRunRemaining"], 0)

    def test_s_arrete_quand_l_eau_a_refroidi_ou_au_bout_du_temps(self):
        v = self.coupe(100).tourne(2).lua("sensors.CLT = 87").tourne(4)
        self.assertEqual(v.commande_pdm()["AfterRunRemaining"], 0)
        v = self.coupe(100).lua("for i = 1, 31000 do onTick() end")
        self.assertEqual(v.commande_pdm()["AfterRunRemaining"], 0)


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

    def test_cible_illisible_le_regime_reste_limite(self):
        """getOutput rend un grand nombre quand le nom n'existe pas dans le firmware."""
        v = Voiture().lua(self.PLEIN + "; outputs.etb1targetWithIdlePosition = 4294967295")
        etb, coupe = v.tourne(12, surveillance=2).lire("etb", "fuelCut")
        self.assertEqual((float(etb), coupe), (0, "true"))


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
