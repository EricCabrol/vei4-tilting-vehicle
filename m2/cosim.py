"""Co-simulation de la FMU M2 (OpenModelica, CVODE) avec des lois de commande Python.

La FMU expose 3 entrées (delta, Tt_f, Tt_r). Les mesures sont lues comme variables internes v.*.
Le correcteur tourne à 100 Hz (bloqueur d'ordre zéro), comme un calculateur embarqué.
"""
from pathlib import Path

import numpy as np
from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave

from m1.controllers import dtc_gains, lqr_gain
from m1.model import steady_turn
from m1.sim import double_lane_change

FMU = Path(__file__).resolve().parent / "build" / "VEI4_Vehicle.fmu"
MESURES = ["v.vx", "v.vy", "v.r", "v.phi", "v.p", "v.psi", "v.X", "v.Y",
           "v.LTR", "v.LTR_f", "v.LTR_r", "v.Fz_min", "v.a_ress"]


class Vehicule:
    """Petite façade sur FMU2Slave : set(entrées), get(mesures), pas de temps."""

    def __init__(self, U0, fmu=FMU, extra=()):
        """extra : variables FMU lues en plus des MESURES (pose complète, efforts par roue...)."""
        md = read_model_description(str(fmu))
        self.vr = {v.name: v.valueReference for v in md.modelVariables}
        self._dir = extract(str(fmu))
        self.fmu = FMU2Slave(guid=md.guid, unzipDirectory=self._dir,
                             modelIdentifier=md.coSimulation.modelIdentifier, instanceName="vei4")
        self.fmu.instantiate()
        self.fmu.setupExperiment(startTime=0.0)
        self.fmu.enterInitializationMode()
        self.fmu.setReal([self.vr["v.U0"]], [U0])
        self.fmu.exitInitializationMode()
        self._noms = MESURES + list(extra)
        self._vr_mes = [self.vr[n] for n in self._noms]
        self._vr_in = [self.vr[n] for n in ("delta", "Tt_f", "Tt_r")]

    def mesures(self):
        return dict(zip(self._noms, self.fmu.getReal(self._vr_mes)))

    def commandes(self, delta, Tt_f, Tt_r):
        self.fmu.setReal(self._vr_in, [delta, Tt_f, Tt_r])

    def pas(self, t, dt):
        self.fmu.doStep(currentCommunicationPoint=t, communicationStepSize=dt)

    def fermer(self):
        # freeInstance() fait planter le processus (runtime FMU OpenModelica 1.27 sous Windows) :
        # on termine proprement l'instance et on laisse le système libérer la mémoire.
        self.fmu.terminate()


def simulate_m2(U, loi, dt=0.01, t_calage=1.0, a=1.00, b=0.90, verbose=False):
    """Double changement de voie sur M2 : loi "DTC", "LQR" ou "MPC", même scénario que M1.

    t_calage : la FMU démarre avec ressorts et pneus hors équilibre, on laisse
    la caisse se poser avant que le scénario commence (abscisse décalée de U.t_calage).
    Le couple d'inclinaison est réparti au prorata de la charge des essieux.
    """
    x1, u1 = steady_turn(U, 1.0)
    kappa, y_ref, s_fin = double_lane_change(U)
    kp, kd = dtc_gains()
    K = lqr_gain(U)
    part_av = b / (a + b)
    if loi == "MPC":
        import time
        from mpc.controller import MPC, Reglages
        from mpc.sim import cap_ref, horizon_courbure
        reg = Reglages()
        ctrl = MPC(U, reg)
        tous_les = round(reg.dt / dt)
        u = np.zeros(2)
    t_qp = []

    v = Vehicule(U)
    s_decal = U * t_calage
    hist = {n: [] for n in MESURES + ["t", "delta", "Tt", "kappa", "s"]}
    t = 0.0
    while t < t_calage + s_fin / U:
        m = v.mesures()
        s = m["v.X"] - s_decal
        k = kappa(s)
        x = np.array([m["v.vy"], m["v.r"], m["v.phi"], m["v.p"]])
        if loi == "DTC":
            u = np.array([k * u1[0], -kp * (x[2] - k * x1[2]) - kd * x[3]])
        elif loi == "LQR":
            u = k * u1 - K @ (x - k * x1)
        elif round(t / dt) % tous_les == 0:          # MPC à 50 Hz, bloqueur entre deux résolutions
            x6 = np.r_[x, m["v.Y"] - y_ref(s), m["v.psi"] - cap_ref(y_ref, s)]
            t0 = time.perf_counter()
            u = ctrl(x6, horizon_courbure(kappa, s, U, reg))
            t_qp.append(time.perf_counter() - t0)
        v.commandes(u[0], u[1] * part_av, u[1] * (1 - part_av))
        for n in MESURES:
            hist[n].append(m[n])
        hist["t"].append(t)
        hist["delta"].append(u[0])
        hist["Tt"].append(u[1])
        hist["kappa"].append(k)
        hist["s"].append(s)
        if verbose and round(t / dt) % 25 == 0:
            print(f"t={t:.2f} s={s:.1f} phi={np.degrees(x[2]):.1f}° LTR={m['v.LTR']:.2f} "
                  f"Fz_min={m['v.Fz_min']:.0f} delta={np.degrees(u[0]):.2f}° Tt={u[1]:.0f}", flush=True)
        v.pas(t, dt)
        t += dt
    v.fermer()

    h = {n: np.array(val) for n, val in hist.items()}
    garde = h["t"] >= t_calage
    h = {n: val[garde] for n, val in h.items()}
    return dict(
        t=h["t"] - t_calage, phi=h["v.phi"], p=h["v.p"], phi_ss=h["kappa"] * x1[2],
        delta=h["delta"], delta_ss=h["kappa"] * u1[0], Tt=h["Tt"],
        y=h["v.Y"], y_ref=np.array([y_ref(s) for s in h["s"]]),
        a_ressentie=h["v.a_ress"], LTR=h["v.LTR"], LTR_f=h["v.LTR_f"], LTR_r=h["v.LTR_r"],
        Fz_min=h["v.Fz_min"], vx=h["v.vx"], tsolve=np.array(t_qp),
    )
