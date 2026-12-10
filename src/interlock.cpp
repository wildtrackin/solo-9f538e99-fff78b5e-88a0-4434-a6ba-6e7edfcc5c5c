#include "interlock.hpp"

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace interlock {

const char* stateName(State s) {
    switch (s) {
        case State::Standby: return "STANDBY";
        case State::Lasing:  return "LASING";
        case State::Lockout: return "LOCKOUT";
    }
    return "UNKNOWN";
}

namespace {

double nowSec() {
    using clock = std::chrono::steady_clock;
    static const auto t0 = clock::now();
    return std::chrono::duration<double>(clock::now() - t0).count();
}

} // namespace

Interlock::Interlock(InterlockConfig cfg) : cfg_(std::move(cfg)) {
    cfg_.params.n = cfg_.fineN;
    status_.config = cfg_;
    status_.lastEvent = "initial power-on: shutter closed, standby c=0";
}

bool Interlock::validateConfig(std::string& err) const {
    if (!(cfg_.params.P > 0.0) || !std::isfinite(cfg_.params.P)) {
        err = "P must be a finite positive number";
        return false;
    }
    for (int k = 0; k < 4; ++k) {
        const double v = cfg_.params.h[k];
        if (!std::isfinite(v) || v < 0.0 || v > 10.0) {
            err = "each side h must be finite and within [0, 10]";
            return false;
        }
    }
    if (!(cfg_.limits.peak > 0.0) || !std::isfinite(cfg_.limits.peak) ||
        !(cfg_.limits.sigma > 0.0) || !std::isfinite(cfg_.limits.sigma)) {
        err = "peak/sigma upper limits must be finite positive numbers";
        return false;
    }
    if (cfg_.coarseN <= 0 || cfg_.fineN <= 0 || cfg_.coarseN > cfg_.fineN) {
        err = "grid orders must satisfy 0 < coarse <= fine";
        return false;
    }
    return true;
}

void Interlock::recompute(double focusC) {
    // Fine grid drives the interlock verdict.
    SolveParams pf = cfg_.params;
    pf.n = cfg_.fineN;
    const double t0 = nowSec();
    SolveResult rf = solve(pf);
    const double t1 = nowSec();

    SolveParams pc = cfg_.params;
    pc.n = cfg_.coarseN;
    SolveResult rc = solve(pc);

    status_.config = cfg_;
    status_.solved = rf.converged && rc.converged;
    status_.peak = rf.peak;
    status_.cOptimal = rf.stats.cOpt;
    status_.sigmaOptimal = rf.stats.sigmaAtC;
    status_.sigma = sigmaAtC(rf, focusC);
    status_.lockedC = focusC;
    status_.peakOk = rf.peak <= cfg_.limits.peak + 1e-12;
    status_.sigmaOk = status_.sigma <= cfg_.limits.sigma + 1e-12;
    status_.coarsePeak = rc.peak;
    status_.coarseSigma = sigmaAtC(rc, focusC);
    status_.solveWallSec = t1 - t0;
    status_.newtonIter = rf.newtonIter;
    status_.cgIter = rf.cgIterTotal;
    status_.peakBytes = rf.peakBytes;
    if (!status_.solved)
        status_.lastError = "solver failed to converge";
}

void Interlock::latchLockout(const std::string& reason) {
    status_.state = State::Lockout;
    status_.lastEvent = "LOCKOUT latched: " + reason +
                        " (shutter closed; will not self-clear)";
}

bool Interlock::lightOn(std::string& err) {
    status_.lastError.clear();
    if (status_.state != State::Standby) {
        err = "light_on rejected: shutter already armed (state " +
              std::string(stateName(status_.state)) + ")";
        status_.lastError = err;
        return false;
    }
    if (!validateConfig(err)) { status_.lastError = err; return false; }

    // Optimise the focus on the fine grid.
    SolveParams pf = cfg_.params;
    pf.n = cfg_.fineN;
    const double t0 = nowSec();
    SolveResult rf = solve(pf);
    const double t1 = nowSec();
    SolveParams pc = cfg_.params;
    pc.n = cfg_.coarseN;
    SolveResult rc = solve(pc);

    const double c = rf.stats.cOpt;
    const double sig = rf.stats.sigmaAtC;
    const bool peakOk = rf.peak <= cfg_.limits.peak + 1e-12;
    const bool sigOk = sig <= cfg_.limits.sigma + 1e-12;

    status_.config = cfg_;
    status_.solved = rf.converged && rc.converged;
    status_.peak = rf.peak;
    status_.cOptimal = c;
    status_.sigmaOptimal = sig;
    status_.coarsePeak = rc.peak;
    status_.coarseSigma = rc.stats.sigmaAtC;
    status_.newtonIter = rf.newtonIter;
    status_.cgIter = rf.cgIterTotal;
    status_.peakBytes = rf.peakBytes;
    status_.solveWallSec = t1 - t0;

    if (!status_.solved) {
        latchLockout("solver did not converge");
        status_.lastError = status_.lastEvent;
        return false;
    }
    if (!peakOk || !sigOk) {
        // Illegal/over-limit request: reject and preserve the standby state.
        status_.lockedC = 0.0;
        status_.sigma = 0.0;
        status_.peakOk = peakOk;
        status_.sigmaOk = sigOk;
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "light_on rejected, standby preserved: peak=%.4f (%s), "
                      "sigmaOpt=%.4f (%s)",
                      rf.peak, peakOk ? "ok" : "OVER LIMIT",
                      sig, sigOk ? "ok" : "OVER LIMIT");
        err = buf;
        status_.lastError = err;
        status_.lastEvent = err;
        return false;
    }

    // Compliant: latch the focus and open the shutter.
    status_.state = State::Lasing;
    status_.lockedC = c;
    status_.sigma = sig;
    status_.peakOk = true;
    status_.sigmaOk = true;
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "light_on accepted: focus c=%.4f locked, shutter open "
                  "(peak=%.4f, sigma=%.4f)", c, rf.peak, sig);
    status_.lastEvent = buf;
    return true;
}

bool Interlock::stop(std::string& err) {
    status_.lastError.clear();
    // Stop is always legal (including from lockout): return to idle c=0.
    status_.state = State::Standby;
    status_.lockedC = 0.0;
    status_.sigma = 0.0;
    status_.peakOk = true;
    status_.sigmaOk = true;
    status_.lastEvent = "beam stopped: shutter closed, standby c=0";
    (void)err;
    return true;
}

bool Interlock::reset(std::string& err) {
    status_.lastError.clear();
    if (status_.state != State::Lockout) {
        err = "reset rejected: not in LOCKOUT (state " +
              std::string(stateName(status_.state)) + ")";
        status_.lastError = err;
        return false;
    }
    if (!validateConfig(err)) { status_.lastError = err; return false; }

    // Re-optimise the focus and re-judge against the current limits.
    SolveParams pf = cfg_.params;
    pf.n = cfg_.fineN;
    SolveResult rf = solve(pf);
    SolveParams pc = cfg_.params;
    pc.n = cfg_.coarseN;
    SolveResult rc = solve(pc);

    const double c = rf.stats.cOpt;
    const double sig = rf.stats.sigmaAtC;
    const bool peakOk = rf.peak <= cfg_.limits.peak + 1e-12;
    const bool sigOk = sig <= cfg_.limits.sigma + 1e-12;

    status_.config = cfg_;
    status_.solved = rf.converged && rc.converged;
    status_.peak = rf.peak;
    status_.cOptimal = c;
    status_.sigmaOptimal = sig;
    status_.coarsePeak = rc.peak;
    status_.coarseSigma = rc.stats.sigmaAtC;
    status_.newtonIter = rf.newtonIter;
    status_.cgIter = rf.cgIterTotal;
    status_.peakBytes = rf.peakBytes;

    if (!status_.solved || !peakOk || !sigOk) {
        // Reset cannot clear the latch: remain in LOCKOUT, prior focus kept.
        status_.lockedC = status_.lockedC; // unchanged
        status_.sigma = status_.solved ? sigmaAtC(rf, status_.lockedC) : 0.0;
        status_.peakOk = peakOk;
        status_.sigmaOk = sigOk;
        char buf[180];
        std::snprintf(buf, sizeof(buf),
                      "reset rejected, LOCKOUT preserved: peak=%.4f (%s), "
                      "sigmaOpt=%.4f (%s)",
                      rf.peak, peakOk ? "ok" : "OVER LIMIT",
                      sig, sigOk ? "ok" : "OVER LIMIT");
        err = buf;
        status_.lastError = err;
        status_.lastEvent = err;
        return false;
    }

    status_.state = State::Lasing;
    status_.lockedC = c;
    status_.sigma = sig;
    status_.peakOk = true;
    status_.sigmaOk = true;
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "reset accepted: focus c=%.4f locked, shutter open "
                  "(peak=%.4f, sigma=%.4f)", c, rf.peak, sig);
    status_.lastEvent = buf;
    return true;
}

bool Interlock::applyUpdate(const InterlockConfig& trial,
                            const std::string& desc, std::string& err) {
    status_.lastError.clear();
    Interlock saved = *this;
    cfg_ = trial;
    if (!validateConfig(err)) {
        *this = saved; // roll back, original state fully preserved
        status_.lastError = err;
        return false;
    }

    if (status_.state == State::Standby) {
        // No beam yet: store the configuration without solving.
        status_.config = cfg_;
        char buf[160];
        std::snprintf(buf, sizeof(buf), "%s accepted in STANDBY (no beam)",
                      desc.c_str());
        status_.lastEvent = buf;
        return true;
    }

    // Lasing or already locked: recompute at the held focus so every metric
    // reflects the new configuration.
    recompute(status_.lockedC);

    if (status_.state == State::Lasing &&
        (!status_.peakOk || !status_.sigmaOk || !status_.solved)) {
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      "%s over limit while lasing: peak=%.4f (%s), "
                      "sigma=%.4f (%s)",
                      desc.c_str(), status_.peak,
                      status_.peakOk ? "ok" : "OVER",
                      status_.sigma,
                      status_.sigmaOk ? "ok" : "OVER");
        latchLockout(buf);
        status_.lastError = buf;
        return false;
    }

    // LOCKOUT is sticky: a compliant recompute does not reopen the shutter.
    char buf[256];
    if (status_.state == State::Lockout) {
        std::snprintf(buf, sizeof(buf),
                      "%s stored and recomputed while LOCKOUT; latch held "
                      "(peak=%.4f, sigma=%.4f, c=%.4f)",
                      desc.c_str(), status_.peak, status_.sigma,
                      status_.lockedC);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "%s while lasing; c=%.4f retained (peak=%.4f, sigma=%.4f)",
                      desc.c_str(), status_.lockedC, status_.peak,
                      status_.sigma);
    }
    status_.lastEvent = buf;
    return true;
}

bool Interlock::updateP(double P, std::string& err) {
    InterlockConfig trial = cfg_;
    trial.params.P = P;
    char desc[96];
    std::snprintf(desc, sizeof(desc), "P=%.6g update", P);
    return applyUpdate(trial, desc, err);
}

bool Interlock::updateH(const SideH& h, std::string& err) {
    InterlockConfig trial = cfg_;
    trial.params.h = h;
    char desc[160];
    std::snprintf(desc, sizeof(desc),
                  "h=[%.3g,%.3g,%.3g,%.3g] update",
                  h[0], h[1], h[2], h[3]);
    return applyUpdate(trial, desc, err);
}

bool Interlock::updateLimits(const Limits& lim, std::string& err) {
    InterlockConfig trial = cfg_;
    trial.limits = lim;
    char desc[128];
    std::snprintf(desc, sizeof(desc),
                  "limits [peak<=%.4f, sigma<=%.4f] update",
                  lim.peak, lim.sigma);
    return applyUpdate(trial, desc, err);
}

namespace {

// Tiny field extractors for the well-formed snapshots this class itself writes.
bool extractDouble(const std::string& json, const std::string& key,
                   double& out) {
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return false;
    p = json.find(':', p);
    if (p == std::string::npos) return false;
    ++p;
    while (p < json.size() &&
           (std::isspace(static_cast<unsigned char>(json[p])) ||
            json[p] == ' '))
        ++p;
    char* end = nullptr;
    const double v = std::strtod(json.c_str() + p, &end);
    if (end == json.c_str() + p) return false;
    out = v;
    return true;
}
bool extractString(const std::string& json, const std::string& key,
                   std::string& out) {
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return false;
    p = json.find(':', p);
    if (p == std::string::npos) return false;
    p = json.find('"', p);
    if (p == std::string::npos) return false;
    const size_t e = json.find('"', p + 1);
    if (e == std::string::npos) return false;
    out = json.substr(p + 1, e - p - 1);
    return true;
}
bool extractH(const std::string& json, SideH& h) {
    const size_t p = json.find("\"h\"");
    if (p == std::string::npos) return false;
    const size_t lb = json.find('[', p);
    const size_t rb = json.find(']', lb);
    if (lb == std::string::npos || rb == std::string::npos) return false;
    std::string arr = json.substr(lb + 1, rb - lb - 1);
    int idx = 0;
    size_t pos = 0;
    while (idx < 4) {
        while (pos < arr.size() &&
               (arr[pos] == ' ' || arr[pos] == ',')) ++pos;
        char* end = nullptr;
        const double v = std::strtod(arr.c_str() + pos, &end);
        if (end == arr.c_str() + pos) return false;
        h[idx++] = v;
        pos = static_cast<size_t>(end - arr.c_str());
    }
    return true;
}

} // namespace

std::string Interlock::snapshot() const {
    const auto& c = cfg_;
    std::ostringstream o;
    o << "{\n"
      << "  \"state\": \"" << stateName(status_.state) << "\",\n"
      << "  \"lockedC\": " << status_.lockedC << ",\n"
      << "  \"P\": " << c.params.P << ",\n"
      << "  \"h\": [" << c.params.h[0] << ", " << c.params.h[1] << ", "
      << c.params.h[2] << ", " << c.params.h[3] << "],\n"
      << "  \"limits\": {\"peak\": " << c.limits.peak
      << ", \"sigma\": " << c.limits.sigma << "},\n"
      << "  \"grid\": {\"coarse\": " << c.coarseN
      << ", \"fine\": " << c.fineN << "}\n"
      << "}\n";
    return o.str();
}

bool Interlock::loadSnapshot(const std::string& json, std::string& err) {
    std::string stateName;
    double lockedC = 0.0, P = 0.0;
    SideH h{};
    double limPeak = 0.0, limSigma = 0.0;
    if (!extractString(json, "state", stateName) ||
        !extractDouble(json, "lockedC", lockedC) ||
        !extractDouble(json, "P", P) || !extractH(json, h) ||
        !extractDouble(json, "peak", limPeak) ||
        !extractDouble(json, "sigma", limSigma)) {
        err = "snapshot missing required fields";
        return false;
    }

    InterlockConfig cfg;
    cfg.params.P = P;
    cfg.params.h = h;
    cfg.limits = {limPeak, limSigma};
    cfg.coarseN = cfg_.coarseN;
    cfg.fineN = cfg_.fineN;
    cfg.params.n = cfg.fineN;
    cfg.params.scheme = cfg_.params.scheme;

    Interlock rebuilt(cfg);
    if (!rebuilt.validateConfig(err)) return false;

    if (stateName == "STANDBY") {
        *this = std::move(rebuilt);
        status_.lastEvent = "restored from snapshot: STANDBY c=0";
        return true;
    }

    // Recompute the field under the persisted configuration and re-judge.
    if (stateName == "LASING" || stateName == "LOCKOUT") {
        rebuilt.recompute(lockedC);
        const bool peakOk = rebuilt.status_.peakOk;
        const bool sigOk = rebuilt.status_.sigmaOk;
        const bool solved = rebuilt.status_.solved;
        if (stateName == "LASING" && peakOk && sigOk && solved) {
            rebuilt.status_.state = State::Lasing;
            rebuilt.status_.lastEvent =
                "restored from snapshot: LASING, focus c held";
        } else {
            // A previously latching condition, or a limit that tightened on
            // disk: keep the non-self-clearing LOCKOUT.
            rebuilt.status_.state = State::Lockout;
            rebuilt.status_.lockedC = lockedC;
            rebuilt.status_.lastEvent =
                "restored from snapshot: LOCKOUT latched (not self-clearing)";
        }
        *this = std::move(rebuilt);
        return true;
    }

    err = "unknown state in snapshot: " + stateName;
    return false;
}

} // namespace interlock
