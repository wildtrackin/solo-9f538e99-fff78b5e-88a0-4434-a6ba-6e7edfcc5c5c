#include "solver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace interlock {

namespace {

constexpr double kWindowHalf = 0.5;      // Omega = [-0.5, 0.5]^2
constexpr double kApertureHalf = 0.25;    // A     = [-0.25, 0.25]^2
constexpr double kApertureArea = 0.5 * 0.5;

// f(u) = ((1+u)^4 - 1)/2 and its derivative.
inline double fRad(double u) {
    const double t = 1.0 + u;
    return 0.5 * (t * t * t * t - 1.0);
}
inline double dfRad(double u) {
    const double t = 1.0 + u;
    return 2.0 * t * t * t;
}

inline bool fdScheme(const SolveParams& p) {
    return p.scheme == Scheme::FdGhost;
}

} // namespace

double nodeX(const SolveParams& p, int i) {
    if (p.scheme == Scheme::CellCentred)
        return -kWindowHalf + (static_cast<double>(i) + 0.5) / p.n;
    return -kWindowHalf + static_cast<double>(i) / p.n;
}
double nodeY(const SolveParams& p, int j) {
    if (p.scheme == Scheme::CellCentred)
        return -kWindowHalf + (static_cast<double>(j) + 0.5) / p.n;
    return -kWindowHalf + static_cast<double>(j) / p.n;
}
int gridNodes(const SolveParams& p) {
    const int N = (p.scheme == Scheme::CellCentred) ? p.n : p.n + 1;
    return N * N;
}

std::vector<std::uint8_t> apertureMask(const SolveParams& p) {
    const int N = (p.scheme == Scheme::CellCentred) ? p.n : p.n + 1;
    std::vector<std::uint8_t> mask(static_cast<std::size_t>(N) * N, 0);
    const double eps = 1e-12;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(p, j);
        for (int i = 0; i < N; ++i) {
            const double x = nodeX(p, i);
            if (std::fabs(x) <= kApertureHalf + eps &&
                std::fabs(y) <= kApertureHalf + eps) {
                mask[static_cast<std::size_t>(j) * N + i] = 1;
            }
        }
    }
    return mask;
}

namespace {

// Structured 5-point operator on the (n+1)^2 node grid.
//
// FdGhost (standard second-order FD with ghost-point Robin elimination):
//   interior edge weight 1/d^2; at a boundary normal direction the
//   ghost node u_g = u_in - 2 d h u makes the edge weight 2/d^2 and the
//   diagonal Robin contribution 2 h / d.
//
// FiniteVolume (vertex-centred d x d control volumes):
//   interior edge weight 1/d; boundary Robin contribution h.
class Operator {
public:
    Operator(const SolveParams& p)
        : n_(p.n), N_(p.scheme == Scheme::CellCentred ? p.n : p.n + 1),
          mode_(p.scheme),
          fd_(p.scheme == Scheme::FdGhost),
          d_(1.0 / p.n),
          edge_(fd_ ? 1.0 / (d_ * d_) : 1.0 / d_),
          hScale_(fd_ ? 2.0 / d_ : 1.0) {
        const std::size_t M = static_cast<std::size_t>(N_) * N_;
        diagStruct_.resize(M);
        for (int j = 0; j < N_; ++j) {
            for (int i = 0; i < N_; ++i) {
                const std::size_t k = static_cast<std::size_t>(j) * N_ + i;
                double a = 0.0;
                int interior = 0;
                if (i > 0)     ++interior; else a += hScale_ * p.h[0];
                if (i < N_ - 1) ++interior; else a += hScale_ * p.h[1];
                if (j > 0)     ++interior; else a += hScale_ * p.h[2];
                if (j < N_ - 1) ++interior; else a += hScale_ * p.h[3];
                a += interior * edge_;
                diagStruct_[k] = a;
            }
        }
    }

    // Normal-direction weight multiplier for the edge toward a neighbour:
    // doubled only across an actual (eliminated ghost) boundary in FD mode.
    double edgeW(int i, int j, int dir) const {
        // dir: 0 west, 1 east, 2 south, 3 north
        const bool boundary =
            (dir == 0 && i == 0) || (dir == 1 && i == N_ - 1) ||
            (dir == 2 && j == 0) || (dir == 3 && j == N_ - 1);
        return (fd_ && boundary) ? 2.0 * edge_ : edge_;
    }

    // y = (A0 + nonlinear diagonal) v ; nonlinear diagonal supplied separately.
    void matvec(const std::vector<double>& v, std::vector<double>& y,
                const std::vector<double>& diagFull) const {
        for (int j = 0; j < N_; ++j) {
            for (int i = 0; i < N_; ++i) {
                const std::size_t k = static_cast<std::size_t>(j) * N_ + i;
                double val = diagFull[k] * v[k];
                if (i > 0)     val -= edgeW(i, j, 0) * v[k - 1];
                if (i < N_ - 1) val -= edgeW(i, j, 1) * v[k + 1];
                if (j > 0)     val -= edgeW(i, j, 2) * v[k - N_];
                if (j < N_ - 1) val -= edgeW(i, j, 3) * v[k + N_];
                y[k] = val;
            }
        }
    }

    double diagStruct(std::size_t k) const { return diagStruct_[k]; }
    double nonlinearScale() const { return fd_ ? 1.0 : d_; }
    int size() const { return N_ * N_; }

private:
    int n_, N_;
    Scheme mode_;
    bool fd_;
    double d_, edge_, hScale_;
    std::vector<double> diagStruct_;
};

// Solve J x = b with Jacobi-preconditioned CG. Returns iterations.
int pcgSolve(const Operator& op, const std::vector<double>& diagFull,
             const std::vector<double>& b, std::vector<double>& x,
             double tol, int maxIter) {
    const std::size_t m = b.size();
    std::vector<double> r(m), z(m), p(m), Ap(m);
    op.matvec(x, Ap, diagFull);
    double bNorm2 = 0.0;
    for (std::size_t k = 0; k < m; ++k) {
        r[k] = b[k] - Ap[k];
        bNorm2 += b[k] * b[k];
    }
    if (bNorm2 == 0.0) return 0;
    for (std::size_t k = 0; k < m; ++k) z[k] = r[k] / diagFull[k];
    p = z;
    double rz = 0.0;
    for (std::size_t k = 0; k < m; ++k) rz += r[k] * z[k];
    const double target = tol * tol * bNorm2;

    int it = 0;
    double rr = 0.0;
    for (std::size_t k = 0; k < m; ++k) rr += r[k] * r[k];
    while (rr > target && it < maxIter) {
        op.matvec(p, Ap, diagFull);
        double pAp = 0.0;
        for (std::size_t k = 0; k < m; ++k) pAp += p[k] * Ap[k];
        if (!(pAp > 0.0)) break; // SPD breakdown guard
        const double alpha = rz / pAp;
        for (std::size_t k = 0; k < m; ++k) {
            x[k] += alpha * p[k];
            r[k] -= alpha * Ap[k];
        }
        rr = 0.0;
        for (std::size_t k = 0; k < m; ++k) rr += r[k] * r[k];
        for (std::size_t k = 0; k < m; ++k) z[k] = r[k] / diagFull[k];
        double rzNew = 0.0;
        for (std::size_t k = 0; k < m; ++k) rzNew += r[k] * z[k];
        const double beta = rzNew / rz;
        for (std::size_t k = 0; k < m; ++k) p[k] = z[k] + beta * p[k];
        rz = rzNew;
        ++it;
    }
    return it;
}

} // namespace

SolveResult solve(const SolveParams& params) {
    SolveResult out;
    out.params = params;
    const int n = params.n;
    const int N = (params.scheme == Scheme::CellCentred) ? n : n + 1;
    const std::size_t M = static_cast<std::size_t>(N) * N;
    const double qIn = params.P / kApertureArea; // uniform density over A

    long long bytes = 0;
    auto track = [&bytes](std::size_t cnt) {
        bytes += static_cast<long long>(cnt * sizeof(double));
    };

    Operator op(params);
    const double nlScale = op.nonlinearScale();

    std::vector<double> u(M, 0.0);               track(M);
    std::vector<double> r(M);                    track(M);
    std::vector<double> du(M);                   track(M);
    std::vector<double> diag(M);                 track(M);
    std::vector<double> rhs(M);                  track(M);
    std::vector<double> uTry(M);                 track(M);
    std::vector<double> rTry(M);                 track(M);
    std::vector<std::uint8_t> mask = apertureMask(params);

    auto residual = [&](const std::vector<double>& field,
                        std::vector<double>& res) {
        double rinf = 0.0;
        for (int j = 0; j < N; ++j) {
            for (int i = 0; i < N; ++i) {
                const std::size_t k = static_cast<std::size_t>(j) * N + i;
                double val = op.diagStruct(k) * field[k];
                if (i > 0)     val -= op.edgeW(i, j, 0) * field[k - 1];
                if (i < N - 1) val -= op.edgeW(i, j, 1) * field[k + 1];
                if (j > 0)     val -= op.edgeW(i, j, 2) * field[k - N];
                if (j < N - 1) val -= op.edgeW(i, j, 3) * field[k + N];
                const double qk = mask[k] ? qIn : 0.0;
                val += nlScale * (fRad(field[k]) - qk);
                res[k] = val;
                rinf = std::max(rinf, std::fabs(val));
            }
        }
        return rinf;
    };

    // Newton convergence uses the residual scaled to PDE units so the
    // criterion is grid independent (FD raw residuals scale with 1/d^2).
    const double convScale = fdScheme(params) ? 1.0 : 1.0 / nlScale;
    auto scaledRes = [&](double rinf) { return rinf * convScale; };

    // Newton iteration with backtracking (also keeps 1+u > 0).
    double rinf = residual(u, r);
    int newtonIter = 0, cgTotal = 0;
    bool converged = scaledRes(rinf) < params.newtonTol;

    while (!converged && newtonIter < params.newtonMaxIter) {
        for (std::size_t k = 0; k < M; ++k)
            diag[k] = op.diagStruct(k) + nlScale * dfRad(u[k]);

        std::fill(du.begin(), du.end(), 0.0);
        for (std::size_t k = 0; k < M; ++k) rhs[k] = -r[k];
        cgTotal += pcgSolve(op, diag, rhs, du, params.cgTol, params.cgMaxIter);

        // Backtracking line search on the residual norm.
        double alpha = 1.0;
        bool accepted = false;
        for (int ls = 0; ls < 30; ++ls) {
            bool physical = true;
            for (std::size_t k = 0; k < M; ++k) {
                uTry[k] = u[k] + alpha * du[k];
                if (uTry[k] <= -0.9999999) { physical = false; break; }
            }
            if (physical) {
                const double rTryInf = residual(uTry, rTry);
                if (rTryInf < rinf) {
                    u.swap(uTry);
                    r.swap(rTry);
                    rinf = rTryInf;
                    accepted = true;
                    break;
                }
            }
            alpha *= 0.5;
        }
        ++newtonIter;
        if (!accepted) {
            // Round-off stagnation: the Newton step can no longer reduce the
            // residual. Accept when the scaled residual is at the floating
            // point floor for this grid (well below engineering tolerance).
            if (scaledRes(rinf) <= 1e-8) converged = true;
            break;
        }
        if (scaledRes(rinf) < params.newtonTol) { converged = true; break; }
    }

    out.u = std::move(u);
    out.residual = scaledRes(rinf);
    out.newtonIter = newtonIter;
    out.cgIterTotal = cgTotal;
    out.converged = converged;
    out.peakBytes = bytes + static_cast<long long>(M * sizeof(std::uint8_t));

    // Peak temperature over the whole window.
    out.peak = *std::max_element(out.u.begin(), out.u.end());

    // Aperture statistics and the minimum-sigma focus c*.
    //
    // w = u + c s, s = x^2 + y^2.  With du = u - mean(u), ds = s - mean(s):
    //   c*   = - sum(du ds) / sum(ds^2)
    //   sig* = sqrt( mean((du + c* ds)^2) )
    double sumU = 0.0, sumS = 0.0;
    int count = 0;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(params, j);
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            if (!mask[k]) continue;
            const double x = nodeX(params, i);
            sumU += out.u[k];
            sumS += x * x + y * y;
            ++count;
        }
    }
    const double meanU = sumU / count;
    const double meanS = sumS / count;
    double covUS = 0.0, varS = 0.0;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(params, j);
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            if (!mask[k]) continue;
            const double x = nodeX(params, i);
            const double duv = out.u[k] - meanU;
            const double dsv = (x * x + y * y) - meanS;
            covUS += duv * dsv;
            varS += dsv * dsv;
        }
    }
    const double cOpt = -covUS / varS;
    double acc = 0.0;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(params, j);
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            if (!mask[k]) continue;
            const double x = nodeX(params, i);
            const double dw = (out.u[k] - meanU) +
                              cOpt * ((x * x + y * y) - meanS);
            acc += dw * dw;
        }
    }
    out.stats.cOpt = cOpt;
    out.stats.sigmaAtC = std::sqrt(acc / count);
    out.stats.meanU = meanU;
    out.stats.count = count;

    return out;
}

double sigmaAtC(const SolveResult& r, double c) {
    const SolveParams& p = r.params;
    const int N = (p.scheme == Scheme::CellCentred) ? p.n : p.n + 1;
    auto mask = apertureMask(p);
    double sumU = 0.0, sumS = 0.0;
    int count = 0;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(p, j);
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            if (!mask[k]) continue;
            const double x = nodeX(p, i);
            sumU += r.u[k];
            sumS += x * x + y * y;
            ++count;
        }
    }
    const double meanU = sumU / count;
    const double meanS = sumS / count;
    double acc = 0.0;
    for (int j = 0; j < N; ++j) {
        const double y = nodeY(p, j);
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            if (!mask[k]) continue;
            const double x = nodeX(p, i);
            const double dw = (r.u[k] - meanU) + c * ((x * x + y * y) - meanS);
            acc += dw * dw;
        }
    }
    return std::sqrt(acc / count);
}

std::string version() {
    return "thermal-interlock solver 1.0.0 (FD-ghost/FV, Newton-PCG)";
}

double energyBalance(SolveResult& r) {
    const SolveParams& p = r.params;
    const double d = 1.0 / p.n;
    const bool cellCentred = p.scheme == Scheme::CellCentred;
    const int N = cellCentred ? p.n : p.n + 1;

    // Volume measure per node. Cell-centred cells all have area d^2; the
    // vertex grid uses half-width edge cells and quarter corner cells.
    auto cellArea = [&](int i, int j) {
        if (cellCentred) return d * d;
        const double wx = (i == 0 || i == N - 1) ? 0.5 * d : d;
        const double wy = (j == 0 || j == N - 1) ? 0.5 * d : d;
        return wx * wy;
    };
    // Boundary length associated with a boundary node.
    auto boundaryLength = [&](int idx) {
        if (cellCentred) return d;                 // full cell face
        return (idx == 0 || idx == N - 1) ? 0.5 * d : d;
    };

    double radiation = 0.0;
    for (int j = 0; j < N; ++j) {
        for (int i = 0; i < N; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * N + i;
            radiation += cellArea(i, j) * fRad(r.u[k]);
        }
    }

    std::array<double, 4> side{0.0, 0.0, 0.0, 0.0};
    auto boundarySum = [&](int sideIdx, bool xDir) {
        double acc = 0.0;
        if (xDir) {
            const int i = (sideIdx == 0) ? 0 : N - 1; // 0=left,1=right
            for (int j = 0; j < N; ++j) {
                const std::size_t k = static_cast<std::size_t>(j) * N + i;
                acc += boundaryLength(j) * p.h[sideIdx] * r.u[k];
            }
        } else {
            const int j = (sideIdx == 2) ? 0 : N - 1; // 2=bottom,3=top
            for (int i = 0; i < N; ++i) {
                const std::size_t k = static_cast<std::size_t>(j) * N + i;
                acc += boundaryLength(i) * p.h[sideIdx] * r.u[k];
            }
        }
        return acc;
    };
    side[0] = boundarySum(0, true);
    side[1] = boundarySum(1, true);
    side[2] = boundarySum(2, false);
    side[3] = boundarySum(3, false);

    double cooling = 0.0;
    for (double v : side) cooling += v;

    r.inputPower = p.P;
    r.coolingPower = cooling;
    r.radiationPower = radiation;
    r.sideCooling = side;
    return std::fabs(p.P - (cooling + radiation)) / p.P;
}

} // namespace interlock
