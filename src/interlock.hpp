// Focus & shutter interlock state machine, built directly on the shared
// solver library.
//
// States:
//   STANDBY  shutter closed, focus c = 0 (the idle initial/stop condition)
//   LASING   shutter open with a locked, limits-compliant focus c
//   LOCKOUT  shutter closed after a limits rejection; stays latched and
//            never self-clears; only an explicit reset can re-evaluate.
//
// Commands:
//   light_on  (STANDBY only): minimise sigma over c; latch c and open the
//             shutter only when peak/sigma limits pass on the fine grid.
//   stop      close the shutter and return to STANDBY (c reset to 0).
//   reset     (LOCKOUT only): re-optimise c; resume lasing when compliant,
//             otherwise remain locked (state preserved on rejection).
//   update    (any state): change P, side h or limits. Illegal values are
//             rejected and the prior state is preserved. While LASING the
//             locked c is kept and the field is recomputed; a limits breach
//             latches LOCKOUT (non self-clearing).
#pragma once

#include "solver.hpp"

#include <array>
#include <string>

namespace interlock {

enum class State { Standby, Lasing, Lockout };

const char* stateName(State s);

struct Limits {
    double peak = 1.92;
    double sigma = 0.035;
};

struct InterlockConfig {
    SolveParams params;            // P, h[4], grid orders, scheme/tolerances
    int coarseN = 64;              // both grids are always computed; the
    int fineN = 128;               // fine grid drives every interlock verdict
    Limits limits;
};

struct InterlockStatus {
    State state = State::Standby;
    InterlockConfig config;
    double lockedC = 0.0;          // focus currently held (0 when standby)
    double peak = 0.0;             // fine-grid field peak
    double sigma = 0.0;            // fine-grid RMS at lockedC
    double cOptimal = 0.0;         // minimum-sigma focus of the fine grid
    double sigmaOptimal = 0.0;
    bool peakOk = true;
    bool sigmaOk = true;
    bool solved = false;           // a fine-grid solution exists
    std::string lastEvent;         // human-readable audit line
    std::string lastError;         // non-empty only on rejected commands
    double coarsePeak = 0.0;
    double coarseSigma = 0.0;
    double solveWallSec = 0.0;
    int newtonIter = 0;
    int cgIter = 0;
    long long peakBytes = 0;
};

class Interlock {
public:
    explicit Interlock(InterlockConfig cfg = {});

    const InterlockStatus& status() const { return status_; }

    // All commands return false and fill lastError when rejected; a rejected
    // command never mutates the operational state.
    bool lightOn(std::string& err);
    bool stop(std::string& err);
    bool reset(std::string& err);
    bool updateP(double P, std::string& err);
    bool updateH(const SideH& h, std::string& err);
    bool updateLimits(const Limits& lim, std::string& err);

    // Deterministic snapshot used for crash/restart persistence. Only the
    // operational state (not derived grid metrics) is serialised; on load the
    // field is recomputed and the limits re-judged.
    std::string snapshot() const;
    bool loadSnapshot(const std::string& json, std::string& err);

private:
    // Recompute both grids with the current config and refresh metrics using
    // the supplied focus (0 for standby, the locked c otherwise).
    void recompute(double focusC);
    bool validateConfig(std::string& err) const;
    void latchLockout(const std::string& reason);
    // Shared path for every in-service config change. Legal changes are
    // always stored; outside standby the field is recomputed at the locked
    // focus so reported metrics never go stale. A breach while LASING latches
    // LOCKOUT; a LOCKOUT never self-clears on config writes.
    bool applyUpdate(const InterlockConfig& trial, const std::string& desc,
                     std::string& err);

    InterlockConfig cfg_;
    InterlockStatus status_;
};

} // namespace interlock
