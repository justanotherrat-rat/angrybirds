// T7 propagation tests.
//  (a) analytic / limiting-case tests that need no reference data;
//  (b) golden-table comparison against the OLD implementation (tests/golden/old_impl_table.csv),
//      which reports PENDING until that table exists.
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <random>
#include <sstream>

#include "propagation.h"
#include "testing.h"

using namespace uavmesh::prop;

TEST(prop_fspl_noise_power) {
  CHECK_NEAR(fsplDb(1000.0, 1.0), 92.45, 0.01);
  CHECK_NEAR(fsplDb(20000.0, 16.0), 142.5, 0.1);
  CHECK_NEAR(noiseFloorDbm(20, 7), -93.99, 0.01);
  CHECK_NEAR(noiseFloorDbm(40, 7) - noiseFloorDbm(20, 7), 3.0103, 1e-3);  // 3 dB per doubling
  CHECK_NEAR(wattsToDbm(1.0), 30.0, 1e-12);
  CHECK_NEAR(wattsToDbm(30.0), 44.771, 1e-3);
  CHECK_NEAR(wattsToDbm(50.0), 46.990, 1e-3);
}

TEST(prop_douglas_table) {
  const double t[10] = {0.0, 0.0125, 0.075, 0.21875, 0.46875, 0.8125, 1.25, 1.875, 2.875, 4.25};
  for (int s = 0; s < 10; ++s) CHECK(douglasRmsWaveHeightM(s) == t[s]);
  CHECK_THROWS_WITH(douglasRmsWaveHeightM(10), "seaState");
  CHECK_THROWS_WITH(douglasRmsWaveHeightM(-1), "seaState");
}

TEST(prop_permittivity_sanity_and_clamping) {
  const auto l = seawaterPermittivity(1.5, 20, 35), ku = seawaterPermittivity(16, 20, 35);
  CHECK(l.real() > 60 && l.real() < 80);
  CHECK(-l.imag() > 40 && -l.imag() < 80);   // conductivity dominated at L-band
  CHECK(ku.real() > 30 && ku.real() < 60);
  CHECK(-ku.imag() > 25 && -ku.imag() < 50);
  CHECK_NEAR(seawaterConductivitySm(20, 35), 4.79, 0.02);
  CHECK_NEAR(seawaterConductivitySm(15, 35), 4.29, 0.02);
  // clamping: -4..40 C, 0..40 ppt
  CHECK(seawaterPermittivity(1.5, 100, 35) == seawaterPermittivity(1.5, 40, 35));
  CHECK(seawaterPermittivity(1.5, -50, 35) == seawaterPermittivity(1.5, -4, 35));
  CHECK(seawaterPermittivity(1.5, 20, 90) == seawaterPermittivity(1.5, 20, 40));
  CHECK(seawaterPermittivity(1.5, 20, -5) == seawaterPermittivity(1.5, 20, 0));
  CHECK_NEAR(seawaterConductivitySm(20, 0), 0.0, 1e-12);  // fresh water: no ionic term
}

TEST(prop_fresnel_normal_incidence) {
  // psi = 90 deg: cos^2 = 0, rho_h = (1 - sqrt(eps))/(1 + sqrt(eps)), rho_v = -rho_h
  const std::complex<double> eps(4.0, 0.0);
  const double psi = kPi / 2;
  CHECK_NEAR(fresnelReflection(eps, psi, false).real(), -1.0 / 3.0, 1e-12);
  CHECK_NEAR(fresnelReflection(eps, psi, true).real(), 1.0 / 3.0, 1e-12);
  // grazing incidence: both polarisations tend to -1
  CHECK_NEAR(std::abs(fresnelReflection(seawaterPermittivity(1.5, 20, 35), 1e-4, false) + 1.0), 0.0, 1e-3);
}

TEST(prop_ament_roughness) {
  CHECK_NEAR(amentFactor(0.0, 0.1, 0.2), 1.0, 1e-15);
  CHECK_NEAR(amentFactor(0.21875, 2.0 * kPi / 180.0, wavelengthM(1.5)), 0.8912, 1e-3);
  CHECK(amentFactor(1.0, 0.05, 0.2) < amentFactor(0.1, 0.05, 0.2));
}

TEST(prop_two_ray_plane_earth_limit) {
  // Low frequency, low grazing angle, horizontal pol, smooth sea: L = 40 log d - 20 log(h1 h2).
  SeaParams sea;
  sea.rmsWaveHeightM = 0.0;
  sea.verticalPol = false;
  const auto r = twoRayLoss(20.0, 20.0, 20000.0, 0.1, sea);
  CHECK_NEAR(r.totalLossDb, 40.0 * std::log10(20000.0) - 20.0 * std::log10(400.0), 0.5);
  CHECK(20000.0 > sea.asymptoticFactor * 40.0);  // asymptotic-phase branch exercised
}

TEST(prop_two_ray_bounds_and_branches) {
  SeaParams sea;
  for (double f : {1.5, 16.0})
    for (double d : {500.0, 5000.0, 50000.0, 150000.0})
      for (double h2 : {25.0, 1500.0, 6100.0}) {
        const auto r = twoRayLoss(25.0, h2, d, f, sea);
        CHECK(std::isfinite(r.totalLossDb));
        // clamp |sum| >= 0.001 caps the fade depth at 60 dB below FSPL; |sum| <= 1 + |rho| < 2
        CHECK(r.totalLossDb <= r.fsplDb + 60.0 + 1e-9);
        CHECK(r.totalLossDb >= r.fsplDb - 6.03);
        CHECK(r.rhoAbs <= 1.0 + 1e-9);
      }
  // Roughness weakens the reflection, so the worst fade cannot be deeper at higher sea state.
  SeaParams rough = sea;
  rough.rmsWaveHeightM = douglasRmsWaveHeightM(6);
  CHECK(twoRayLoss(25, 3000, 40000, 16.0, rough).rhoAbs < twoRayLoss(25, 3000, 40000, 16.0, sea).rhoAbs);
}

TEST(prop_nakagami_m) {
  CHECK_NEAR(nakagamiM(0.0), 4.0 / 3.0, 1e-12);          // K = 1
  CHECK_NEAR(nakagamiM(6.0), 2.7684, 1e-3);
  CHECK_NEAR(nakagamiM(10.0), 121.0 / 21.0, 1e-12);      // K = 10 -> m = 11^2/21
  CHECK(nakagamiM(-60.0) < 1.0 + 1e-5 && nakagamiM(-60.0) >= 1.0);  // K -> 0 gives Rayleigh (m = 1)
}

TEST(prop_pointing_loss) {
  CHECK_NEAR(beamwidthDeg(30.0), std::sqrt(27.0), 1e-12);
  CHECK_NEAR(pointingLossDb(std::sqrt(27.0), 30.0), 12.0, 1e-12);
  CHECK_NEAR(pointingLossDb(1.0, 30.0), 12.0 / 27.0, 1e-12);
  CHECK_NEAR(pointingLossDb(50.0, 30.0), 30.0, 1e-12);  // capped
  // old uncapped mean: 12 * 2 sigma^2 / bw^2
  CHECK_NEAR(meanPointingLossDb(1.0, 30.0), 12.0 * 2.0 / 27.0, 1e-12);
  // exact capped mean vs Monte Carlo (deterministic seed)
  for (auto [sigma, gain] : {std::pair{6.0, 30.0}, {1.0, 30.0}, {1.5, 25.0}}) {
    std::mt19937_64 rng(12345);
    std::normal_distribution<double> n(0.0, sigma);
    double sum = 0;
    const int N = 400000;
    for (int k = 0; k < N; ++k) {
      const double ex = n(rng), ey = n(rng);
      sum += pointingLossDb(std::hypot(ex, ey), gain);
    }
    CHECK_NEAR(sum / N, meanPointingLossCappedDb(sigma, gain), 0.1);
  }
  CHECK(meanPointingLossDb(0.0, 30.0) == 0.0 && meanPointingLossCappedDb(0.0, 30.0) == 0.0);
}

TEST(prop_incomplete_gamma_and_outage) {
  for (double x : {0.1, 0.5, 2.0, 7.0}) CHECK_NEAR(regularisedGammaP(1.0, x), 1.0 - std::exp(-x), 1e-12);
  CHECK_NEAR(regularisedGammaP(2.0, 3.0), 1.0 - std::exp(-3.0) * 4.0, 1e-12);
  for (double x : {0.3, 2.5}) CHECK_NEAR(regularisedGammaP(0.5, x), std::erf(std::sqrt(x)), 1e-12);  // both branches
  CHECK(regularisedGammaP(3.0, 0.0) == 0.0);
  CHECK_NEAR(regularisedGammaP(3.0, 1e4), 1.0, 1e-12);
  // Rayleigh (m=1): P(out) = 1 - exp(-req/mean)
  CHECK_NEAR(fadingOutageProb(20.0, 5.0, 1.0), 1.0 - std::exp(-std::pow(10.0, -1.5)), 1e-12);
  CHECK_NEAR(fadingOutageProb(5.0, 5.0, 2000.0), 0.5, 0.02);  // large m: nearly deterministic, median ~ mean
  CHECK(fadingOutageProb(40.0, 5.0, 2.77) < 1e-6);
  CHECK(fadingOutageProb(-10.0, 5.0, 2.77) == 1.0);        // margin <= -10 dB cutoff (old behaviour)
  CHECK(fadingOutageProb(-4.0, 5.0, 2.77) < 1.0);          // margin -9 dB: still exact
  CHECK(fadingOutageProb(15.0, 5.0, 2.77) > fadingOutageProb(25.0, 5.0, 2.77));
}

// ---- (b) golden table from the old implementation -------------------------------------------
// CSV, '#' comments allowed. Rows: func,arg1,...,argN,expected,tol
//   two_ray,f_ghz,h1,h2,d_m,seaState,polV,tempC,salPpt,expected_loss_db,tol_db
//   eps_re|eps_im,f_ghz,tempC,salPpt,expected,tol
//   ament,rmsH_m,psi_rad,f_ghz,expected,tol
//   nakagami_m,k_db,expected,tol
//   point_loss,err_deg,gain_dbi,expected_db,tol
//   mean_point,sigma_deg,gain_dbi,expected_db,tol
//   outage,mean_snr_db,req_snr_db,m,expected,tol
TEST(T7_golden_table_against_old_implementation) {
  const char* env = std::getenv("UAVMESH_GOLDEN");
  const std::string path = env ? env : "tests/golden/old_impl_table.csv";
  std::ifstream in(path);
  if (!in) {
    ++testing::failures();
    std::cerr << "T7 golden table not found: " << path << " (run tests from the project root, or set UAVMESH_GOLDEN)\n";
    return;
  }
  std::string line;
  int rows = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> f;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) f.push_back(c);
    auto v = [&](size_t k) { return std::strtod(f.at(k).c_str(), nullptr); };
    const std::string fn = f.at(0);
    double got, want, tol;
    if (fn == "two_ray") {
      SeaParams sea;
      sea.rmsWaveHeightM = douglasRmsWaveHeightM(static_cast<int>(v(5)));
      sea.verticalPol = v(6) != 0;
      sea.tempC = v(7);
      sea.salinityPpt = v(8);
      got = twoRayLoss(v(2), v(3), v(4), v(1), sea).totalLossDb; want = v(9); tol = v(10);
    } else if (fn == "eps_re" || fn == "eps_im") {
      const auto e = seawaterPermittivity(v(1), v(2), v(3));
      got = fn == "eps_re" ? e.real() : -e.imag(); want = v(4); tol = v(5);
    } else if (fn == "ament") { got = amentFactor(v(1), v(2), wavelengthM(v(3))); want = v(4); tol = v(5);
    } else if (fn == "nakagami_m") { got = nakagamiM(v(1)); want = v(2); tol = v(3);
    } else if (fn == "point_loss") { got = pointingLossDb(v(1), v(2)); want = v(3); tol = v(4);
    } else if (fn == "mean_point") { got = meanPointingLossDb(v(1), v(2)); want = v(3); tol = v(4);
    } else if (fn == "outage") { got = fadingOutageProb(v(1), v(2), v(3)); want = v(4); tol = v(5);
    } else { ++testing::failures(); std::cerr << "unknown golden function " << fn << "\n"; continue; }
    ++rows;
    if (!(std::fabs(got - want) <= tol)) {
      ++testing::failures();
      std::cerr << "golden mismatch: " << line << " -> got " << got << "\n";
    }
  }
  std::cout << "    [T7 golden] compared " << rows << " rows against the old implementation\n";
}
