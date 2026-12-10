// Pure propagation / link maths (no ns-3 dependency, so it is unit-testable standalone).
#pragma once
#include <complex>

namespace uavmesh {
namespace prop {

constexpr double kSpeedOfLight = 299792458.0;
constexpr double kPi = 3.14159265358979323846;

struct SeaParams {
  double rmsWaveHeightM = 0.075;  // Douglas state 3 by default (set from seaState)
  double tempC = 20.0;
  double salinityPpt = 35.0;
  bool verticalPol = true;
  double asymptoticFactor = 20.0;  // use asymptotic phase when d > factor * (h1 + h2)
  double minSum = 0.001;           // clamp on |1 + rho e^{-j dPhi} r1/r2|
};

struct TwoRayResult {
  double totalLossDb = 0;  // FSPL(r1) - 20 log10 |sum|
  double fsplDb = 0;       // FSPL at the direct-ray length r1
  double r1 = 0, r2 = 0;
  double grazingRad = 0;
  double deltaPhiRad = 0;
  double rhoAbs = 0;  // |rho| after roughness
};

double wavelengthM(double fGHz);
double fsplDb(double distM, double fGHz);
double wattsToDbm(double watts);
double noiseFloorDbm(double widthMHz, double noiseFigureDb, double densityDbmHz = -174.0);

double douglasRmsWaveHeightM(int seaState);  // throws std::out_of_range outside 0..9

// ITU-R P.527-6 sea-water permittivity (ported from the old program), eps = eps' - j eps''.
double seawaterConductivitySm(double tempC, double salinityPpt);
std::complex<double> seawaterPermittivity(double fGHz, double tempC, double salinityPpt);

std::complex<double> fresnelReflection(std::complex<double> eps, double grazingRad, bool vertical);
double amentFactor(double rmsWaveHeightM, double grazingRad, double lambdaM);
TwoRayResult twoRayLoss(double hTxM, double hRxM, double horizDistM, double fGHz, const SeaParams& sea);

double nakagamiM(double kFactorDb);  // m = (K+1)^2 / (2K+1)

double beamwidthDeg(double gainDbi, double beamK = 27000.0);
double pointingLossDb(double errDeg, double gainDbi, double coeffDb = 12.0, double capDb = 30.0,
                      double beamK = 27000.0);
// Mean pointing loss of ONE end, uncapped: coeff * 2 sigma^2 / bw^2 (identical to the old
// MeanPointingLossDb; used by the link budget so results match the old program).
double meanPointingLossDb(double sigmaPerAxisDeg, double gainDbi, double coeffDb = 12.0,
                          double capDb = 30.0, double beamK = 27000.0);
// Exact E[min(cap, coeff*(theta/bw)^2)] for Rayleigh theta (reference only, not used by the report).
double meanPointingLossCappedDb(double sigmaPerAxisDeg, double gainDbi, double coeffDb = 12.0,
                                double capDb = 30.0, double beamK = 27000.0);

double regularisedGammaP(double a, double x);
// P(instantaneous SNR < required) for unit-mean Nakagami-m power fading.
double fadingOutageProb(double meanSnrDb, double reqSnrDb, double m);

}  // namespace prop
}  // namespace uavmesh
