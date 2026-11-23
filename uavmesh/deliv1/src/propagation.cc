#include "propagation.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uavmesh {
namespace prop {

namespace {
const std::complex<double> J(0.0, 1.0);
}

double wavelengthM(double fGHz) { return kSpeedOfLight / (fGHz * 1e9); }

double fsplDb(double distM, double fGHz) {
  // 20log10(4 pi d f / c); 20log10(4 pi / c) = -147.55
  return 20.0 * std::log10(distM) + 20.0 * std::log10(fGHz * 1e9) +
         20.0 * std::log10(4.0 * kPi / kSpeedOfLight);
}

double wattsToDbm(double watts) { return 10.0 * std::log10(watts * 1000.0); }

double noiseFloorDbm(double widthMHz, double noiseFigureDb, double densityDbmHz) {
  return densityDbmHz + 10.0 * std::log10(widthMHz * 1e6) + noiseFigureDb;
}

double douglasRmsWaveHeightM(int seaState) {
  static const double table[10] = {0.0, 0.0125, 0.075, 0.21875, 0.46875,
                                   0.8125, 1.25, 1.875, 2.875, 4.25};
  if (seaState < 0 || seaState > 9) throw std::out_of_range("seaState must be 0..9");
  return table[seaState];
}

double seawaterConductivitySm(double tempC, double salinityPpt) {
  const double T = std::clamp(tempC, -4.0, 40.0), S = std::clamp(salinityPpt, 0.0, 40.0);
  const double s35 = 2.903602 + 8.607e-2 * T + 4.738817e-4 * T * T - 2.991e-6 * T * T * T +
                     4.3047e-9 * T * T * T * T;
  const double r15 = S * (37.5109 + 5.45216 * S + 0.014409 * S * S) / (1004.75 + 182.283 * S + S * S);
  const double a0 = (6.9431 + 3.2841 * S - 0.099486 * S * S) / (84.85 + 69.024 * S + S * S);
  const double a1 = 49.843 - 0.2276 * S + 0.00198 * S * S;
  const double rt15 = 1.0 + a0 * (T - 15.0) / (a1 + T);
  return s35 * r15 * rt15;
}

std::complex<double> seawaterPermittivity(double fGHz, double tempC, double salinityPpt) {
  // Recommendation ITU-R P.527-6, Sec. 5.1.2, eqs (6)-(27): double-Debye + ionic conductivity.
  // Ported from the old uav_mesh_eval.cc (SeaWaterPermittivity); inputs clamped, not extrapolated.
  const double T = std::clamp(tempC, -4.0, 40.0), S = std::clamp(salinityPpt, 0.0, 40.0);
  const double th = 300.0 / (T + 273.15) - 1.0;
  const double es = 77.66 + 103.3 * th;
  const double e1 = 0.0671 * es;
  const double einf = 3.52 - 7.52 * th;
  const double f1 = 20.20 - 146.4 * th + 316.0 * th * th;
  const double f2 = 39.8 * f1;
  const double ess = es * std::exp(-3.33330e-3 * S + 4.74868e-6 * S * S);
  const double f1s = f1 * (1.0 + S * (2.3232e-3 - 7.9208e-5 * T + 3.6764e-6 * T * T +
                                      3.5594e-7 * T * T * T + 8.9795e-9 * T * T * T * T));
  const double e1s = e1 * std::exp(-6.28908e-3 * S + 1.76032e-4 * S * S - 9.22144e-5 * T * S);
  const double f2s = f2 * (1.0 + S * (-1.99723e-2 + 1.81176e-4 * T));
  const double einfs = einf * (1.0 + S * (-2.04265e-3 + 1.57883e-4 * T));
  const double sigma = seawaterConductivitySm(T, S);
  const double x1 = fGHz / f1s, x2 = fGHz / f2s;
  const double epsRe = (ess - e1s) / (1.0 + x1 * x1) + (e1s - einfs) / (1.0 + x2 * x2) + einfs;
  const double epsIm = x1 * (ess - e1s) / (1.0 + x1 * x1) + x2 * (e1s - einfs) / (1.0 + x2 * x2) +
                       18.0 * sigma / fGHz;
  return {epsRe, -epsIm};  // e^{+jwt} convention: eps = eps' - j eps''
}

std::complex<double> fresnelReflection(std::complex<double> eps, double grazingRad, bool vertical) {
  const double s = std::sin(grazingRad), c = std::cos(grazingRad);
  const std::complex<double> root = std::sqrt(eps - c * c);
  return vertical ? (eps * s - root) / (eps * s + root) : (s - root) / (s + root);
}

double amentFactor(double rmsWaveHeightM, double grazingRad, double lambdaM) {
  const double g = 2.0 * kPi * rmsWaveHeightM * std::sin(grazingRad) / lambdaM;
  return std::exp(-2.0 * g * g);
}

TwoRayResult twoRayLoss(double hTx, double hRx, double horizDist, double fGHz, const SeaParams& sea) {
  TwoRayResult r;
  const double d = std::max(horizDist, 1.0);
  const double h1 = std::max(hTx, 0.1), h2 = std::max(hRx, 0.1);  // 10 cm floor (as old code)
  const double lambda = wavelengthM(fGHz);
  r.r1 = std::hypot(d, h1 - h2);
  r.r2 = std::hypot(d, h1 + h2);
  r.grazingRad = std::atan2(h1 + h2, d);
  const std::complex<double> eps = seawaterPermittivity(fGHz, sea.tempC, sea.salinityPpt);
  const std::complex<double> rho = fresnelReflection(eps, r.grazingRad, sea.verticalPol) *
                                   amentFactor(sea.rmsWaveHeightM, r.grazingRad, lambda);
  r.rhoAbs = std::abs(rho);
  r.deltaPhiRad = (d > sea.asymptoticFactor * (h1 + h2))
                      ? 4.0 * kPi * h1 * h2 / (lambda * d)
                      : 2.0 * kPi * (r.r2 - r.r1) / lambda;
  const std::complex<double> sum = 1.0 + rho * std::exp(-J * r.deltaPhiRad) * (r.r1 / r.r2);
  r.fsplDb = fsplDb(r.r1, fGHz);
  r.totalLossDb = r.fsplDb - 20.0 * std::log10(std::max(std::abs(sum), sea.minSum));
  return r;
}

double nakagamiM(double kFactorDb) {
  const double k = std::pow(10.0, kFactorDb / 10.0);
  return (k + 1.0) * (k + 1.0) / (2.0 * k + 1.0);
}

double beamwidthDeg(double gainDbi, double beamK) {
  return std::sqrt(beamK / std::pow(10.0, gainDbi / 10.0));
}

double pointingLossDb(double errDeg, double gainDbi, double coeffDb, double capDb, double beamK) {
  const double bw = beamwidthDeg(gainDbi, beamK);
  return std::min(capDb, coeffDb * (errDeg / bw) * (errDeg / bw));
}

double meanPointingLossDb(double sigma, double gainDbi, double coeffDb, double /*capDb*/, double beamK) {
  // Matches the old MeanPointingLossDb: E[e^2] = 2 sigma^2 per end, cap ignored.
  if (sigma <= 0.0) return 0.0;
  const double bw = beamwidthDeg(gainDbi, beamK);
  return coeffDb * 2.0 * sigma * sigma / (bw * bw);
}

double meanPointingLossCappedDb(double sigma, double gainDbi, double coeffDb, double capDb, double beamK) {
  if (sigma <= 0.0) return 0.0;
  const double bw = beamwidthDeg(gainDbi, beamK);
  // theta^2 = 2 sigma^2 X with X ~ Exp(1)  =>  E[min(cap, aX)] = a (1 - e^{-cap/a})
  const double a = coeffDb * 2.0 * sigma * sigma / (bw * bw);
  return a * (1.0 - std::exp(-capDb / a));
}

double regularisedGammaP(double a, double x) {
  if (a <= 0.0) throw std::invalid_argument("regularisedGammaP: a must be > 0");
  if (x <= 0.0) return 0.0;
  const double logPre = -x + a * std::log(x) - std::lgamma(a);
  if (x < a + 1.0) {
    double ap = a, term = 1.0 / a, sum = term;
    for (int n = 0; n < 10000; ++n) {
      ap += 1.0;
      term *= x / ap;
      sum += term;
      if (std::fabs(term) < std::fabs(sum) * 1e-16) break;
    }
    return sum * std::exp(logPre);
  }
  const double tiny = 1e-300;
  double b = x + 1.0 - a, c = 1.0 / tiny, d = 1.0 / b, h = d;
  for (int i = 1; i < 10000; ++i) {
    const double an = -i * (i - a);
    b += 2.0;
    d = an * d + b;
    if (std::fabs(d) < tiny) d = tiny;
    c = b + an / c;
    if (std::fabs(c) < tiny) c = tiny;
    d = 1.0 / d;
    const double del = d * c;
    h *= del;
    if (std::fabs(del - 1.0) < 1e-16) break;
  }
  return 1.0 - std::exp(logPre) * h;
}

double fadingOutageProb(double meanSnrDb, double reqSnrDb, double m) {
  if (m <= 0.0) throw std::invalid_argument("fadingOutageProb: m must be > 0");
  // Old-program behaviour, kept on purpose: margin <= -10 dB is reported as exactly 1.0.
  // run_replications.py treats outage >= 1 as "no usable link", so this must not drift.
  if (meanSnrDb - reqSnrDb <= -10.0) return 1.0;
  const double x = m * std::pow(10.0, (reqSnrDb - meanSnrDb) / 10.0);
  return std::min(1.0, std::max(0.0, regularisedGammaP(m, x)));
}

}  // namespace prop
}  // namespace uavmesh
