"""Ideal-nozzle estimate of an engine's thrust and Isp from KSA's own reaction tables
(Content/Core/Reactions.xml: chamber temperature, gamma and molar mass by mixture ratio and
ln pressure). Frozen flow at chamber gamma, so it only approximates KSA's model; the game's
numbers are the ones to trust.
Run: python tools/engine_estimate.py"""
import math, os, sys
import xml.etree.ElementTree as ET

KSA = os.environ.get("KSA_DIR", r"C:\Program Files\Ahwoo\Games\Kitten Space Agency")
root = ET.parse(os.path.join(KSA, "Content", "Core", "Reactions.xml")).getroot()

def gas(reaction, mr, p_pa):
    r = next(e for e in root.iter("MixtureReaction") if e.get("Id") == reaction)
    conds = [(float(c.get("Value")), c) for c in r.iter("MixtureRatioCondition")]
    def at(c):
        rows = [(float(p.find("LnPressure").get("Value")), float(p.find("Temperature").get("K")),
                 float(p.find("Gamma").get("Value")), float(p.find("MolarMass").get("GPerMol"))) for p in c.iter("PressureCondition")]
        lp = math.log(p_pa)
        rows.sort()
        lo = max([x for x in rows if x[0] <= lp] or [rows[0]])
        hi = min([x for x in rows if x[0] >= lp] or [rows[-1]])
        f = 0 if hi[0] == lo[0] else (lp - lo[0]) / (hi[0] - lo[0])
        return [lo[i] + f * (hi[i] - lo[i]) for i in (1, 2, 3)]
    conds.sort(key=lambda x: x[0])
    lo = max([x for x in conds if x[0] <= mr], key=lambda x: x[0])
    hi = min([x for x in conds if x[0] >= mr], key=lambda x: x[0])
    a, b = at(lo[1]), at(hi[1])
    f = 0 if hi[0] == lo[0] else (mr - lo[0]) / (hi[0] - lo[0])
    return [a[i] + f * (b[i] - a[i]) for i in range(3)]

def mach_from_ar(ar, k):
    m = 3.0
    for _ in range(200):
        f = (1 / m) * ((2 / (k + 1)) * (1 + (k - 1) / 2 * m * m)) ** ((k + 1) / (2 * (k - 1))) - ar
        h = 1e-6
        f2 = (1 / (m + h)) * ((2 / (k + 1)) * (1 + (k - 1) / 2 * (m + h) ** 2)) ** ((k + 1) / (2 * (k - 1))) - ar
        m -= f / ((f2 - f) / h)
    return m

def engine(name, reaction, mr, pc_bar, exit_d, ar):
    pc = pc_bar * 1e5
    T, k, M = gas(reaction, mr, pc)
    R = 8314.46 / M
    ae = math.pi * exit_d ** 2 / 4
    at = ae / ar
    me = mach_from_ar(ar, k)
    pe = pc * (1 + (k - 1) / 2 * me * me) ** (-k / (k - 1))
    cstar = math.sqrt(k * R * T) / (k * math.sqrt((2 / (k + 1)) ** ((k + 1) / (k - 1))))
    mdot = pc * at / cstar
    ve = math.sqrt(2 * k / (k - 1) * R * T * (1 - (pe / pc) ** ((k - 1) / k)))
    for label, pa in (("sea level", 101325.0), ("vacuum", 0.0)):
        F = mdot * ve + (pe - pa) * ae
        print(f"{name:<22} {label:<9} thrust {F/1e6:6.3f} MN ({F/1e3:7.1f} kN)  Isp {F/mdot/9.80665:5.0f} s   (Tc {T:.0f} K, gamma {k:.3f}, M {M:.1f}, mdot {mdot:.0f} kg/s, pe {pe/1e3:.0f} kPa)")

if __name__ == "__main__":
    engine("Raptor (sea level)", "Methalox", 3.6, 350, 1.3, 34)
    engine("Raptor Vacuum", "Methalox", 3.6, 350, 2.3, (2.3 / 1.3) ** 2 * 34)
    engine("stock LR91 Sea", "Hydrolox", 5.5, 150, 2.5, 21)


def thermal_gas(reaction, temp_k, p_pa):
    """Gamma and molar mass of a ThermalReaction (a heated single propellant) at a core
    temperature and pressure, from its table: nearest temperature row, pressure interpolated."""
    r = next(e for e in root.iter("ThermalReaction") if e.get("Id") == reaction)
    conds = [(float(c.get("K")), c) for c in r.iter("TemperatureCondition")]
    _, c = min(conds, key=lambda x: abs(x[0] - temp_k))
    rows = sorted((float(p.find("LnPressure").get("Value")), float(p.find("Gamma").get("Value")),
                   float(p.find("MolarMass").get("GPerMol"))) for p in c.iter("PressureCondition"))
    lp = math.log(p_pa)
    lo = max([x for x in rows if x[0] <= lp] or [rows[0]])
    hi = min([x for x in rows if x[0] >= lp] or [rows[-1]])
    f = 0 if hi[0] == lo[0] else (lp - lo[0]) / (hi[0] - lo[0])
    return lo[1] + f * (hi[1] - lo[1]), lo[2] + f * (hi[2] - lo[2]), min(conds)[0]


def thermal_engine(name, reaction, temp_k, pc_bar, exit_d, ar):
    """As engine(), for a ThermalCore: the propellant heated to temp_k and expanded."""
    pc = pc_bar * 1e5
    k, M, t_min = thermal_gas(reaction, temp_k, pc)
    R = 8314.46 / M
    ae = math.pi * exit_d ** 2 / 4
    at = ae / ar
    me = mach_from_ar(ar, k)
    pe = pc * (1 + (k - 1) / 2 * me * me) ** (-k / (k - 1))
    cstar = math.sqrt(k * R * temp_k) / (k * math.sqrt((2 / (k + 1)) ** ((k + 1) / (k - 1))))
    mdot = pc * at / cstar
    ve = math.sqrt(2 * k / (k - 1) * R * temp_k * (1 - (pe / pc) ** ((k - 1) / k)))
    for label, pa in (("sea level", 101325.0), ("vacuum", 0.0)):
        F = mdot * ve + (pe - pa) * ae
        print(f"{name:<22} {label:<9} thrust {F/1e6:6.3f} MN ({F/1e3:7.1f} kN)  Isp {F/mdot/9.80665:5.0f} s   (T {temp_k:.0f} K, table from {t_min:.0f} K, gamma {k:.3f}, M {M:.1f}, mdot {mdot:.1f} kg/s, pe {pe/1e3:.0f} kPa)")
