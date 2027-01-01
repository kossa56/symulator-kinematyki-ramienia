"""
Generuje dane referencyjne z Robotics Toolbox for Python (P. Corke) do testów programu w C (tests/test_rtb.c).

Uruchomienie (z katalogu projektu):
    python -m venv .venv
    .venv/Scripts/python -m pip install roboticstoolbox-python
    .venv/Scripts/python tools/gen_rtb_fixtures.py

Wynik: tests/fixtures/rtb_models.txt (prosty format tekstowy) – dla każdego modelu tabela DH, base/tool oraz
N losowych konfiguracji z macierzą TCP (fkine), jakobianem w układzie bazy (jacob0)
i manipulowalnością Yoshikawy; dla PUMA 560 dodatkowo rozwiązania ikine_a.
"""
import os
import sys

import numpy as np

N = int(os.environ.get("N_SAMPLES", "250"))
MODELS = ["Puma560", "UR3", "UR5", "UR10", "Stanford", "Panda", "LWR4", "KR5", "IRB140", "Cobra600", "Planar3"]
OUT = os.path.join(os.path.dirname(__file__), "..", "tests", "fixtures", "rtb_models.txt")


def link_row(L):
    if L.isrevolute:
        return {"type": "R", "theta": float(L.offset), "d": float(L.d), "a": float(L.a), "alpha": float(L.alpha)}
    return {"type": "P", "theta": float(L.theta), "d": float(L.offset), "a": float(L.a), "alpha": float(L.alpha)}


def qlim_of(L):
    if L.qlim is None:
        return [-np.pi, np.pi] if L.isrevolute else [0.0, 1.0]
    return [float(L.qlim[0]), float(L.qlim[1])]



def write_txt(out, path):
    """Format: 'model <nazwa> <n> <mdh>', n wierszy 'dh typ theta d a alpha qlo qhi', 'base' 16 liczb, 'tool' 16 liczb,
    'samples N', potem N linii: q(n) T(16) J(6n, wierszami) w; na końcu 'pumaik M' i M linii: q(6) T(16) k sol1(6) … solk(6)."""
    f17 = lambda v: repr(float(v))
    with open(path, "w", encoding="ascii", newline="\n") as f:
        f.write(f"# RTB {out['rtb_version']}\n")
        for key, m in out["models"].items():
            n = len(m["dh"])
            f.write(f"model {key} {n} {int(m['mdh'])}\n")
            for row, lim in zip(m["dh"], m["qlim"]):
                f.write("dh " + row["type"] + " " + " ".join(f17(row[k]) for k in ("theta", "d", "a", "alpha")) + " " + " ".join(map(f17, lim)) + "\n")
            f.write("base " + " ".join(map(f17, m["base"])) + "\n")
            f.write("tool " + " ".join(map(f17, m["tool"])) + "\n")
            f.write(f"samples {len(m['samples'])}\n")
            for s in m["samples"]:
                vals = list(s["q"]) + list(s["T"]) + [x for r in s["J"] for x in r] + [s["w"]]
                f.write(" ".join(map(f17, vals)) + "\n")
        f.write(f"pumaik {len(out['puma_ik'])}\n")
        for c in out["puma_ik"]:
            vals = list(c["q"]) + list(c["T"]) + [len(c["solutions"])] + [x for s in c["solutions"] for x in s]
            f.write(" ".join(map(f17, vals)) + "\n")


def main():
    import roboticstoolbox as rtb

    rng = np.random.default_rng(12345)
    out = {"rtb_version": rtb.__version__, "models": {}}
    for name in MODELS:
        r = getattr(rtb.models.DH, name)()
        lims = np.array([qlim_of(L) for L in r.links])
        samples = []
        for _ in range(N):
            q = lims[:, 0] + (lims[:, 1] - lims[:, 0]) * rng.random(r.n)
            T = r.fkine(q).A
            J = r.jacob0(q)
            samples.append({
                "q": q.tolist(),
                "T": T.reshape(-1).tolist(),
                "J": J.tolist(),
                "w": float(r.manipulability(q)),
            })
        out["models"][name] = {
            "name": r.name,
            "mdh": bool(r.mdh),
            "dh": [link_row(L) for L in r.links],
            "qlim": lims.tolist(),
            "base": r.base.A.reshape(-1).tolist(),
            "tool": r.tool.A.reshape(-1).tolist(),
            "samples": samples,
        }
        print(f"{name}: {N} próbek", file=sys.stderr)

    # IK analityczna PUMA 560 – wszystkie 8 konfiguracji
    puma = rtb.models.DH.Puma560()
    ik = []
    for _ in range(60):
        q = np.array([rng.uniform(-2.5, 2.5), rng.uniform(-0.6, 3.5), rng.uniform(-3.5, 0.6),
                      rng.uniform(-1.8, 2.8), rng.uniform(-1.6, 1.6), rng.uniform(-4, 4)])
        T = puma.fkine(q)
        sols = []
        for cfg in ["lun", "lun", "ldn", "run", "rdn", "luf", "ldf", "ruf", "rdf"]:
            s = puma.ikine_a(T, config=cfg)
            if s.success:
                sols.append(np.asarray(s.q).tolist())
        ik.append({"q": q.tolist(), "T": T.A.reshape(-1).tolist(), "solutions": sols})
    out["puma_ik"] = ik

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    write_txt(out, OUT)
    print("zapisano", os.path.abspath(OUT), file=sys.stderr)


if __name__ == "__main__":
    main()
