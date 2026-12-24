"""Pure, short SIM-09 campaign gates (no numerical-solver dependency)."""
import math

G = 9.80665
BETA = 4 * G
WRONG = 1.2 * BETA

TRAIN = (-.15, -.05, .05, .15)
HELD = (-.2, -.1, .1, .2)
SEEDS = tuple(range(91001, 91021))
SCALE_FACTORS = (1., 1.7, 2., 3.)
PROFILE_TOL_WHITENED = 1e-6


def scale_parameters(params, k):
    m, mw, jw, inertia, length, torque = params
    return (k*m, k*mw, k*jw, k*inertia, length, k*torque)


def i1_gate(cases, oracle_error, rank):
    """Require the actual computed profiles, not just matching Rust trajectories."""
    if set(cases) != {"F3-2", "F3-3", "F3-1.7", "CE1", "CE2"}:
        return False
    errors = [*cases.values(), oracle_error]
    for key, count in (("scale", 4), ("lumped", 3)):
        raw = rank.get(key+"_profile_max_si", [])
        whitened = rank.get(key+"_profile_whitened", [])
        if len(raw) != count or len(whitened) != count:
            return False
        if not all(math.isfinite(x) and 0 <= x <= PROFILE_TOL_WHITENED for x in whitened):
            return False
        errors.extend(raw)
    return all(math.isfinite(x) and 0 <= x <= 1e-8 for x in errors)


def estimate_pass(row):
    return row.get("status") == "ESTIMATE" and 0 <= row["relative_error"] <= .01


def i2_gate(clean, counts):
    return (len(clean) == 4 and all(estimate_pass(r) for r in clean)
            and set(counts) == {str(a) for a in TRAIN}
            and all(18 <= n <= 20 for n in counts.values()))


def prediction_gate(reported, wrong):
    if len(reported) != 3 or len(wrong) != 3:
        return False
    return all(math.isfinite(a) and math.isfinite(b) and 0 <= a <= limit
               and b >= 0 and a <= (1e-8 if b == 0 else .5*b)
               for a, b, limit in zip(reported, wrong, (.01, .05, .2)))


def angle_consistency(rows):
    """Common-beta weighted heterogeneity screen, conditional on known noise.
    Independent fits, linearized variance = 1 / whitened_sensitivity**2.
    Four angles, one common parameter -> asymptotic chi-square(3), 5%.
    Not a certificate that the model or the pose metadata are correct.
    """
    if len(rows) != 4 or {r.get("angle") for r in rows} != set(TRAIN):
        return {"status": "INCOMPLETE"}
    if any(r.get("status") != "ESTIMATE" for r in rows):
        return {"status": "INDIVIDUAL_REJECTION"}
    betas = [r["beta"] for r in rows]
    weights = [r["sensitivity"]**2 for r in rows]
    if not all(math.isfinite(b) and math.isfinite(w) and w > 0
               for b, w in zip(betas, weights)):
        return {"status": "INVALID"}
    mean = sum(b*w for b,w in zip(betas,weights))/sum(weights)
    q = sum(w*(b-mean)**2 for b,w in zip(betas,weights))
    return {"status": "CONSISTENT" if q <= 7.814728 else "INCONSISTENT",
            "common_beta": mean, "chi2_df3": q, "threshold": 7.814728}
