// Command-line bench/harness for the shared solver library.
//
// Usage:
//   thermal_cli solve [--P P] [--n n] [--h l,r,b,t] [--c c] [--scheme cc|fd|fv]
//   thermal_cli scenario   (four reference scenarios on 64/128 grids,
//                           fine grid judged)
//   thermal_cli balance    (integrated energy-balance check on both grids)
//   thermal_cli bench      (timing / memory self-check)
#include "solver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using interlock::SideH;
using interlock::SolveParams;
using interlock::SolveResult;

namespace {

double nowSec() {
    using clock = std::chrono::steady_clock;
    static const auto t0 = clock::now();
    return std::chrono::duration<double>(clock::now() - t0).count();
}

void printResult(const SolveResult& r, double lockedC, const char* tag) {
    SolveResult rr = r;
    const double imbalance = energyBalance(rr);
    const double sigLocked = interlock::sigmaAtC(r, lockedC);
    std::printf("[%s] n=%d P=%.6f h=[%.3g,%.3g,%.3g,%.3g]\n", tag,
                r.params.n, r.params.P, r.params.h[0], r.params.h[1],
                r.params.h[2], r.params.h[3]);
    std::printf("    peak=%.6f  cOpt=%.6f  sigmaOpt=%.6f  sigma(c=%.4f)=%.6f\n",
                r.peak, r.stats.cOpt, r.stats.sigmaAtC, lockedC, sigLocked);
    std::printf("    energy: input=%.8f cooling=%.8f radiation=%.8f "
                "relative gap=%.3e\n",
                rr.inputPower, rr.coolingPower, rr.radiationPower, imbalance);
    std::printf("    converged=%d newton=%d cg=%d residual=%.3e peakMem=%.2f MiB\n",
                r.converged, r.newtonIter, r.cgIterTotal, r.residual,
                r.peakBytes / (1024.0 * 1024.0));
}

SolveParams baseParams(int n) {
    SolveParams p;
    p.n = n;
    p.P = 14.0;
    p.h = {8.0, 8.0, 8.0, 8.0};
    return p;
}

void runScenario(const char* name, const SolveParams& p, double lockedC,
                 double limPeak, double limSigma) {
    SolveResult r = interlock::solve(p);
    const double sigLocked = interlock::sigmaAtC(r, lockedC);
    const bool peakOk = r.peak <= limPeak + 1e-12;
    const bool sigmaOk = sigLocked <= limSigma + 1e-12;
    std::printf("%-34s n=%3d peak=%8.4f (lim %.3f %s)  sigma(c=%5.2f)=%7.4f "
                "(lim %.3f %s)  cOpt=%6.3f\n",
                name, p.n, r.peak, limPeak, peakOk ? "OK" : "FAIL",
                lockedC, sigLocked, limSigma, sigmaOk ? "OK" : "FAIL",
                r.stats.cOpt);
    if (!r.converged) std::printf("    *** SOLVER DID NOT CONVERGE ***\n");
}

} // namespace

int main(int argc, char** argv) {
    std::string cmd = argc > 1 ? argv[1] : "scenario";

    if (cmd == "solve") {
        SolveParams p = baseParams(128);
        double lockedC = -1.0; // negative => report optimal c
        for (int k = 2; k < argc; ++k) {
            auto need = [&](int off) {
                if (k + off >= argc) { std::fprintf(stderr, "missing value\n"); std::exit(2); }
            };
            if (!std::strcmp(argv[k], "--P")) { need(1); p.P = std::atof(argv[++k]); }
            else if (!std::strcmp(argv[k], "--n")) { need(1); p.n = std::atoi(argv[++k]); }
            else if (!std::strcmp(argv[k], "--h")) {
                need(1);
                std::string s = argv[++k];
                std::replace(s.begin(), s.end(), ',', ' ');
                std::sscanf(s.c_str(), "%lf %lf %lf %lf", &p.h[0], &p.h[1],
                            &p.h[2], &p.h[3]);
            }
            else if (!std::strcmp(argv[k], "--c")) { need(1); lockedC = std::atof(argv[++k]); }
            else if (!std::strcmp(argv[k], "--scheme")) {
                need(1);
                ++k;
                if (!std::strcmp(argv[k], "fv"))
                    p.scheme = interlock::Scheme::FiniteVolume;
                else if (!std::strcmp(argv[k], "cc"))
                    p.scheme = interlock::Scheme::CellCentred;
                else
                    p.scheme = interlock::Scheme::FdGhost;
            }
            else { std::fprintf(stderr, "unknown arg %s\n", argv[k]); return 2; }
        }
        const double t0 = nowSec();
        SolveResult r = interlock::solve(p);
        const double t1 = nowSec();
        if (lockedC < 0.0) lockedC = r.stats.cOpt;
        printResult(r, lockedC, "solve");
        std::printf("    wall=%.3f s\n", t1 - t0);
        return r.converged ? 0 : 1;
    }

    if (cmd == "balance") {
        // Verify the integrated energy balance on both grids: input power P
        // equals boundary water-cooling loss plus volumetric radiation loss.
        int rc = 0;
        for (int n : {64, 128}) {
            SolveParams p = baseParams(n);
            SolveResult r = interlock::solve(p);
            SolveResult rr = r;
            const double gap = energyBalance(rr);
            std::printf("n=%d  P=%.8f  cooling=%.8f [%.4f,%.4f,%.4f,%.4f]  "
                        "radiation=%.8f  |gap|/P=%.3e %s\n",
                        n, rr.inputPower, rr.coolingPower,
                        rr.sideCooling[0], rr.sideCooling[1],
                        rr.sideCooling[2], rr.sideCooling[3],
                        rr.radiationPower, gap,
                        gap < 1e-8 ? "OK" : "CHECK");
            if (gap >= 1e-8) rc = 1;
        }
        return rc;
    }

    if (cmd == "bench") {
        for (int n : {64, 128}) {
            SolveParams p = baseParams(n);
            const double t0 = nowSec();
            SolveResult r = interlock::solve(p);
            const double t1 = nowSec();
            printResult(r, r.stats.cOpt, "bench");
            std::printf("    wall=%.3f s\n", t1 - t0);
        }
        return 0;
    }

    if (cmd == "scenario") {
        // Reference scenarios from the interlock specification.
        // Limits: peak <= 1.92, sigma <= 0.035; tolerances +/-3e-3 / c +/-0.03.
        const double LIM_PEAK = 1.92, LIM_SIGMA = 0.035;

        // S1: power-on at h=8 on both grid orders; fine grid judged.
        // Reference: peak 1.756, c 7.62, sigma 0.019.
        SolveResult r1coarse, r1;
        for (int n : {64, 128}) {
            SolveParams p = baseParams(n);
            SolveResult r = interlock::solve(p);
            char tag[40];
            std::snprintf(tag, sizeof(tag), "S1 power-on n=%d", n);
            printResult(r, r.stats.cOpt, tag);
            if (n == 64) r1coarse = r; else r1 = r;
        }
        const double cLocked = r1.stats.cOpt;
        std::printf("coarse/fine peak diff = %.2e, c diff = %.2e\n",
                    std::fabs(r1coarse.peak - r1.peak),
                    std::fabs(r1coarse.stats.cOpt - r1.stats.cOpt));

        // S2: left+bottom h -> 0, keep locked c; expect sigma 0.072 -> lockout,
        // reset re-opt rejected because limits still exceeded.
        {
            SolveParams p = baseParams(128);
            p.h = {0.0, 8.0, 0.0, 8.0}; // left, right, bottom, top
            runScenario("S2 LB h=0, locked c", p, cLocked, LIM_PEAK, LIM_SIGMA);
            SolveResult r = interlock::solve(p);
            runScenario("S2 reset, optimal c (rejected)", p, r.stats.cOpt,
                        LIM_PEAK, LIM_SIGMA);
        }

        // S3: all sides h=0.5, keep locked c; expect sigma 0.047 -> lockout,
        // then reset -> optimal c 5.95 and lasing resumes.
        {
            SolveParams p = baseParams(128);
            p.h = {0.5, 0.5, 0.5, 0.5};
            runScenario("S3 all h=0.5, locked c", p, cLocked, LIM_PEAK, LIM_SIGMA);
            SolveResult r = interlock::solve(p);
            runScenario("S3 reset, optimal c", p, r.stats.cOpt, LIM_PEAK, LIM_SIGMA);
        }

        // S4: all sides h=0 (radiation only), expect peak 1.93 -> lockout.
        {
            SolveParams p = baseParams(128);
            p.h = {0.0, 0.0, 0.0, 0.0};
            runScenario("S4 all h=0, locked c", p, cLocked, LIM_PEAK, LIM_SIGMA);
            SolveResult r = interlock::solve(p);
            runScenario("S4 reset, optimal c (rejected)", p, r.stats.cOpt,
                        LIM_PEAK, LIM_SIGMA);
        }
        return 0;
    }

    std::fprintf(stderr, "usage: thermal_cli [solve|scenario|bench|balance]\n");
    return 2;
}
