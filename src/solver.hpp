// Thermal radiation / Robin-cooled laser window solver library.
//
// Model (square window Omega = [-0.5, 0.5]^2, side length L = 1):
//
//   -laplacian(u) + ((1+u)^4 - 1)/2 = q          in Omega
//   -du/dn = h_side * u                            on each side
//
// Power P > 0 is spread uniformly over aperture A = [-1/4, 1/4]^2
// (q = P / |A| = 4 P inside A, 0 elsewhere).
//
// Focus/shutter interlock optics: inside A, w = u + c (x^2 + y^2);
// the optimal focus c minimises the RMS deviation of w from its mean.
//
// The discretisation is a vertex-centred finite-volume scheme on an
// (n+1) x (n+1) grid (n = grid "order", Delta = 1/n). Each Newton step
// solves the symmetric positive-definite Jacobian with matrix-free
// preconditioned conjugate gradients, so peak working memory is O(n^2)
// (well under the 32 MiB budget at n = 128).
#pragma once

#include <array>
#include <vector>
#include <string>
#include <cstdint>

namespace interlock {

// Four side Robin coefficients, in order left, right, bottom, top.
using SideH = std::array<double, 4>;

// Discretisation of the Robin condition -du/dn = h u.
//   FdGhost: standard 5-point finite differences with ghost-point
//            elimination (boundary edge weight 2/d^2, diagonal +2h/d).
//   FiniteVolume: vertex-centred finite volumes (edge weight 1/d, h/d).
//   CellCentred: n x n interior control volumes, Robin faces at half-cell
//            distance (edge weight 1/d, boundary diagonal h; cell centres
//            live at -0.5 + (i+0.5) d).
enum class Scheme { FdGhost, FiniteVolume, CellCentred };

struct SolveParams {
    double P = 14.0;              // total power uniformly spread over A
    SideH h = {8.0, 8.0, 8.0, 8.0}; // h per side, each in [0, 10]
    int n = 128;                  // grid order (cells per side)
    Scheme scheme = Scheme::CellCentred;
    double newtonTol = 1e-10;     // infinity-norm residual tolerance
    int newtonMaxIter = 60;
    double cgTol = 1e-13;         // relative PCG residual tolerance
    int cgMaxIter = 50000;
};

struct ApertureStats {
    double cOpt = 0.0;            // argmin_c RMS(w - mean(w))
    double sigmaAtC = 0.0;        // RMS(w - mean(w)) evaluated at cOpt
    double meanU = 0.0;           // mean of u over A
    int count = 0;                // number of grid nodes inside A
};

struct SolveResult {
    SolveParams params;
    std::vector<double> u;        // length gridNodes(), row major (y outer, x inner)
    double peak = 0.0;            // max u over the whole window
    ApertureStats stats;
    int newtonIter = 0;
    int cgIterTotal = 0;
    double residual = 0.0;        // final Newton infinity-norm residual
    long long peakBytes = 0;      // estimated solver working-set bytes
    bool converged = false;
    // Global energy balance (integrated over the window):
    //   input P  ==  Robin/water-cooling loss + radiation loss
    // computed by discrete integration of the solved field.
    double inputPower = 0.0;      // always P
    double coolingPower = 0.0;    // boundary integral of h u (per side kept too)
    double radiationPower = 0.0;  // volume integral of ((1+u)^4-1)/2
    std::array<double, 4> sideCooling{0.0, 0.0, 0.0, 0.0};
};

// Global energy-balance breakdown for a solved field; fills the power fields
// of the result in place. Returns |P - (cooling + radiation)| / P.
double energyBalance(SolveResult& r);

// Solve the boundary value problem. The returned stats always describe the
// minimum-sigma focus; sigmaAtC for an arbitrary locked c follows
// SigmaAtLockedC().
SolveResult solve(const SolveParams& params);

// RMS of (w - mean(w)) over A for an arbitrary focus c, given a solved field.
double sigmaAtC(const SolveResult& r, double c);

// Grid helpers (physical coordinates of node indices).
double nodeX(const SolveParams& p, int i);  // i = 0..n  -> [-0.5, 0.5]
double nodeY(const SolveParams& p, int j);
int gridNodes(const SolveParams& p);        // (n+1)^2
std::vector<std::uint8_t> apertureMask(const SolveParams& p);

// Human-readable convergence/error summary.
std::string version();

} // namespace interlock
