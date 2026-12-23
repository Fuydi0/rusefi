#!/usr/bin/env python3
"""Teste la liaison ABS de l'ECU (ecu_abs.lua) avec ecu_can_rx.lua et ecu_shift.lua,
dans Lua 5.4 avec des imitations des fonctions de rusEFI. Trames relues avec
exige/can/exige.dbc.

    pip install cantools ; apt install lua5.4
    python3 exige/tests/test_abs.py
"""
import os
import subprocess
import tempfile
import unittest

import cantools

RACINE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DBC = cantools.database.load_file(os.path.join(RACINE, "can", "exige.dbc"))
FICHIERS = ["ecu_can_rx.lua", "ecu_shift.lua", "ecu_abs.lua"]
LUA = os.environ.get("LUA", "lua5.4")

MOCKS = r"""
log = {}
sensors = { RPM = 3000, AcceleratorPedal = 0, TPS1 = 0, AuxLinear1 = 50, AuxLinear2 = 50 }
outputs = {}
etb, timing = 0, 0
function note(s) log[#log + 1] = s end
function txCan(bus, id, ext, data)
  local t = {}
  for i = 1, #data do t[i] = string.format("%d", data[i]) end
  note("TX " .. id .. " " .. table.concat(t, ","))
end
function canRxAdd(id) end
function setTickRate(r) end
function findSetting(name, default) return default end
function findCurveIndex(name) return nil end
function findTableIndex(name) return nil end
function getSensor(name) return sensors[name] end
function getOutput(name) return outputs[name] or 0 end
function getDigital(i) return false end
function setEtbAdd(v) etb = v end
function pas() readInputs() updateAbs() end
function setTimingAdd(v) timing = v end
function setTorqueReductionState(a) note("CUT " .. tostring(a)) end
Sensor = { new = function(name) return { setTimeout = function() end, set = function() end } end }
"""


def run(steps):
    code = MOCKS
    for name in FICHIERS:
        with open(os.path.join(RACINE, "lua", name), encoding="utf-8") as f:
            code += f.read() + "\n"
    code += "\n".join(steps) + '\nfor i = 1, #log do print(log[i]) end\nprint("ETB " .. etb)\nprint("TIMING " .. timing)\n'
    with tempfile.NamedTemporaryFile("w", suffix=".lua", delete=False, encoding="utf-8") as f:
        f.write(code)
        path = f.name
    try:
        out = subprocess.run([LUA, path], capture_output=True, text=True, check=True).stdout
    finally:
        os.unlink(path)
    return out.splitlines()


def status(counter, msr=False, asr=False, msr_pct=0, asr_pct=99.45):
    data = DBC.encode_message(0x303, {
        "AbsActive": 0, "BrakeTcsActive": 0, "AsrRequest": int(asr), "MsrRequest": int(msr),
        "AbsLamp": 0, "TcsLamp": 0, "BrakeFailLamp": 0, "AbsLinkOk": 1,
        "AsrTarget": asr_pct, "MsrTarget": msr_pct, "AbsLevel": 2, "RearToothCount": 48,
        "MasterCylPressure": 0, "Counter": counter})
    return "onCanRx(1, 0x303, 8, {" + ",".join(str(b) for b in data) + "})"


def value(lines, key):
    return float([l for l in lines if l.startswith(key + " ")][-1].split(" ")[1])


def frames101(lines):
    out = []
    for l in lines:
        if l.startswith("TX 257 "):
            data = bytes(int(x) for x in l.split(" ")[2].split(","))
            out.append(DBC.decode_message(0x101, data))
    return out


class LiaisonAbs(unittest.TestCase):
    def test_frein_moteur_ouvre_le_papillon_pied_leve(self):
        lines = run([status(1, msr=True, msr_pct=19.5), "pas()"])
        self.assertAlmostEqual(value(lines, "ETB"), 19.5 * 0.3, places=1)

    def test_frein_moteur_ignore_pied_sur_l_accelerateur(self):
        lines = run(["sensors.AcceleratorPedal = 30", status(1, msr=True, msr_pct=19.5), "pas()"])
        self.assertEqual(value(lines, "ETB"), 0)

    def test_etat_abs_trop_vieux_ignore(self):
        lines = run([status(1, msr=True, msr_pct=19.5)] + ["pas()"] * 12)
        self.assertEqual(value(lines, "ETB"), 0)

    def test_coup_de_gaz_et_frein_moteur_s_additionnent(self):
        lines = run([status(1, msr=True, msr_pct=10), "setEtbAdd(5)", "pas()"])
        self.assertAlmostEqual(value(lines, "ETB"), 5 + 3, places=1)
        lines = run([status(1, msr=True, msr_pct=10), "setEtbAdd(5)", "pas()", "setEtbAdd(0)", "pas()"])
        self.assertAlmostEqual(value(lines, "ETB"), 3, places=1)

    def test_baisse_de_couple_asr(self):
        lines = run([status(1, asr=True, asr_pct=60), "pas()"])
        self.assertAlmostEqual(value(lines, "TIMING"), -8.0, places=0)
        lines = run([status(1), "pas()"])
        self.assertEqual(value(lines, "TIMING"), 0)

    def test_evenements_de_rapport_dans_0x101(self):
        lines = run(["setTorqueReductionState(true)", "pas()"])
        self.assertEqual(frames101(lines)[-1]["ShiftEvent"], 1)
        lines = run(["setEtbAdd(4)", "pas()"])
        self.assertEqual(frames101(lines)[-1]["ShiftEvent"], 2)
        lines = run(["setEtbAdd(4)"] + ["pas()"] * 6)
        self.assertEqual(frames101(lines)[-1]["ShiftEvent"], 0, "tenu 50 ms puis remis à 0")
        self.assertIn("CUT true", run(["setTorqueReductionState(true)"]))

    def test_couple_estime(self):
        lines = run(["sensors.TPS1 = 40", "pas()"])
        f = frames101(lines)[-1]
        self.assertEqual(f["EngineTorque"], 40)


if __name__ == "__main__":
    unittest.main(verbosity=2)
