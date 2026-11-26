// OLD propagation math, transcribed verbatim from uav_mesh_eval.cc (v6) with ns-3 removed.
// Only comments were stripped. Build: g++ -std=c++17 -o old_ref old_reference.cc && ./old_ref > old_impl_table.csv
// Do NOT "fix" anything here: its job is to be the reference the new code is compared against.
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>

[[maybe_unused]] static int g_seaState = 3;
[[maybe_unused]] static bool g_polV = true;
static double g_seaTempC = 20.0;
static double g_salinityPpt = 35.0;
static double g_pointSigmaShipDeg = 1.0;
static double g_pointSigmaUavDeg = 1.5;
static double g_gainKuShipDb = 30.0;
static double g_gainKuUavDb = 25.0;

static double Fspl(double d, double fGhz) { return 20.0 * std::log10(4.0 * M_PI * d * fGhz * 1e9 / 299792458.0); }

struct SeaPermittivity { double epsRe; double epsIm; };

static SeaPermittivity SeaWaterPermittivity(double fGhz, double tC, double sPpt)
{
    const double T = std::min(std::max(tC, -4.0), 40.0);
    const double S = std::min(std::max(sPpt, 0.0), 40.0);
    const double th = 300.0 / (T + 273.15) - 1.0;
    const double es = 77.66 + 103.3 * th;
    const double e1 = 0.0671 * es;
    const double einf = 3.52 - 7.52 * th;
    const double f1 = 20.20 - 146.4 * th + 316.0 * th * th;
    const double f2 = 39.8 * f1;
    const double ess = es * std::exp(-3.33330e-3 * S + 4.74868e-6 * S * S);
    const double f1s =
        f1 * (1.0 + S * (2.3232e-3 - 7.9208e-5 * T + 3.6764e-6 * T * T + 3.5594e-7 * T * T * T +
                         8.9795e-9 * T * T * T * T));
    const double e1s = e1 * std::exp(-6.28908e-3 * S + 1.76032e-4 * S * S - 9.22144e-5 * T * S);
    const double f2s = f2 * (1.0 + S * (-1.99723e-2 + 1.81176e-4 * T));
    const double einfs = einf * (1.0 + S * (-2.04265e-3 + 1.57883e-4 * T));
    const double s35 = 2.903602 + 8.607e-2 * T + 4.738817e-4 * T * T - 2.991e-6 * T * T * T +
                       4.3047e-9 * T * T * T * T;
    const double r15 = S * (37.5109 + 5.45216 * S + 1.4409e-2 * S * S) /
                       (1004.75 + 182.283 * S + S * S);
    const double a0 = (6.9431 + 3.2841 * S - 9.9486e-2 * S * S) / (84.850 + 69.024 * S + S * S);
    const double a1 = 49.843 - 0.2276 * S + 0.198e-2 * S * S;
    const double rt15 = 1.0 + a0 * (T - 15.0) / (a1 + T);
    const double sigma = s35 * r15 * rt15;
    const double x1 = fGhz / f1s;
    const double x2 = fGhz / f2s;
    const double epsRe = (ess - e1s) / (1.0 + x1 * x1) + (e1s - einfs) / (1.0 + x2 * x2) + einfs;
    const double epsIm = x1 * (ess - e1s) / (1.0 + x1 * x1) +
                         x2 * (e1s - einfs) / (1.0 + x2 * x2) + 18.0 * sigma / fGhz;
    return {epsRe, epsIm};
}

static std::complex<double> FresnelReflectionCoefficient(double grazingRad, double freqGhz, bool vertical)
{
    const SeaPermittivity sw = SeaWaterPermittivity(freqGhz, g_seaTempC, g_salinityPpt);
    std::complex<double> eps(sw.epsRe, -sw.epsIm);
    const double sinPsi = std::sin(grazingRad);
    const double cosPsi = std::cos(grazingRad);
    const std::complex<double> root = std::sqrt(eps - cosPsi * cosPsi);
    const std::complex<double> Rh = (sinPsi - root) / (sinPsi + root);
    const std::complex<double> Rv = (eps * sinPsi - root) / (eps * sinPsi + root);
    return vertical ? Rv : Rh;
}

static double SeaStateRmsHeight(int seaState)
{
    static const double table[] = {0.0, 0.0125, 0.075, 0.21875, 0.46875, 0.8125, 1.25, 1.875, 2.875, 4.25};
    const int s = std::min(std::max(seaState, 0), 9);
    return table[s];
}

static double RoughnessFactor(double grazingRad, double freqGhz, int seaState)
{
    const double lambda = 299792458.0 / (freqGhz * 1e9);
    const double sigmaH = SeaStateRmsHeight(seaState);
    const double g = (2.0 * M_PI * sigmaH * std::sin(grazingRad)) / lambda;
    return std::exp(-2.0 * g * g);
}

static double TwoRaySeaLoss(double d, double h1, double h2, double freqGhz, int seaState, bool vertical)
{
    d = std::max(d, 1.0);
    h1 = std::max(h1, 0.1);
    h2 = std::max(h2, 0.1);
    const double r1 = std::sqrt(d * d + (h1 - h2) * (h1 - h2));
    const double r2 = std::sqrt(d * d + (h1 + h2) * (h1 + h2));
    const double grazing = std::atan((h1 + h2) / d);
    const double lambda = 299792458.0 / (freqGhz * 1e9);
    double dPhi;
    if (d > 20.0 * (h1 + h2)) dPhi = (4.0 * M_PI * h1 * h2) / (lambda * d);
    else dPhi = 2.0 * M_PI * (r2 - r1) / lambda;
    const std::complex<double> reflCoef = FresnelReflectionCoefficient(grazing, freqGhz, vertical);
    const double rough = RoughnessFactor(grazing, freqGhz, seaState);
    const std::complex<double> rho = reflCoef * rough;
    const std::complex<double> sumTerm = 1.0 + rho * std::polar(1.0, -dPhi) * (r1 / r2);
    const double factor = std::max(std::abs(sumTerm), 1.0e-3);
    return Fspl(r1, freqGhz) - 20.0 * std::log10(factor);
}

static double KdbToNakagamiM(double kDb)
{
    const double k = std::pow(10.0, kDb / 10.0);
    return (k + 1.0) * (k + 1.0) / (2.0 * k + 1.0);
}
static double BeamwidthDeg(double gainDbi) { return std::sqrt(27000.0 / std::pow(10.0, gainDbi / 10.0)); }
static double PointingLossDb(double exDeg, double eyDeg, double beamwidthDeg)
{
    const double e2 = exDeg * exDeg + eyDeg * eyDeg;
    return std::min(12.0 * e2 / (beamwidthDeg * beamwidthDeg), 30.0);
}
static double MeanPointingLossDb()
{
    const double bs = BeamwidthDeg(g_gainKuShipDb);
    const double bu = BeamwidthDeg(g_gainKuUavDb);
    return 12.0 * 2.0 * g_pointSigmaShipDeg * g_pointSigmaShipDeg / (bs * bs) +
           12.0 * 2.0 * g_pointSigmaUavDeg * g_pointSigmaUavDeg / (bu * bu);
}
static double RegLowerIncGamma(double a, double x)
{
    if (x <= 0.0) return 0.0;
    double term = 1.0 / a;
    double sum = term;
    for (int n = 1; n < 2000; ++n)
    {
        term *= x / (a + n);
        sum += term;
        if (term < 1.0e-15 * sum) break;
    }
    return std::min(1.0, sum * std::exp(-x + a * std::log(x) - std::lgamma(a)));
}
static double FadeOutageProb(double m, double marginDb)
{
    if (marginDb <= -10.0) return 1.0;
    return RegLowerIncGamma(m, m * std::pow(10.0, -marginDb / 10.0));
}

// ---------------------------------------------------------------- table generator
int main()
{
    std::printf("# Generated by tests/golden/old_reference.cc (old math, verbatim). Schema: tests/golden/README.md\n");
    // two-ray: bands x heights x ranges x sea states x polarisation
    for (double f : {1.5, 16.0})
        for (double h1 : {25.0, 30.0})
            for (double h2 : {25.0, 300.0, 1500.0, 3000.0, 6100.0})
                for (double d : {300.0, 1000.0, 5000.0, 20000.0, 50000.0, 120000.0})
                    for (int ss : {0, 3, 6, 9})
                        for (int pol : {1, 0})
                        {
                            g_seaTempC = 20; g_salinityPpt = 35;
                            std::printf("two_ray,%g,%g,%g,%g,%d,%d,20,35,%.12g,1e-6\n", f, h1, h2, d, ss, pol,
                                        TwoRaySeaLoss(d, h1, h2, f, ss, pol));
                        }
    // temperature / salinity variants
    for (double T : {-4.0, 5.0, 28.0, 40.0})
        for (double S : {0.0, 10.0, 35.0, 40.0})
            for (double f : {1.5, 16.0})
            {
                g_seaTempC = T; g_salinityPpt = S;
                std::printf("two_ray,%g,25,3000,30000,3,1,%g,%g,%.12g,1e-6\n", f, T, S,
                            TwoRaySeaLoss(30000, 25, 3000, f, 3, true));
            }
    // permittivity (includes out-of-range inputs, which must be clamped identically)
    for (double f : {1.5, 16.0})
        for (double T : {-10.0, -4.0, 10.0, 20.0, 40.0, 60.0})
            for (double S : {-3.0, 0.0, 20.0, 35.0, 40.0, 55.0})
            {
                const SeaPermittivity e = SeaWaterPermittivity(f, T, S);
                std::printf("eps_re,%g,%g,%g,%.12g,1e-6\n", f, T, S, e.epsRe);
                std::printf("eps_im,%g,%g,%g,%.12g,1e-6\n", f, T, S, e.epsIm);
            }
    for (double h : {0.0, 0.21875, 1.25, 4.25})
        for (double psi : {0.001, 0.02, 0.1})
            for (double f : {1.5, 16.0})
            {
                // RoughnessFactor takes a sea state; use the table height via a matching state
                int ss = h == 0.0 ? 0 : h == 0.21875 ? 3 : h == 1.25 ? 6 : 9;
                std::printf("ament,%g,%g,%g,%.12g,1e-9\n", h, psi, f, RoughnessFactor(psi, f, ss));
            }
    for (double k : {-100.0, -10.0, 0.0, 6.0, 10.0, 20.0})
        std::printf("nakagami_m,%g,%.12g,1e-9\n", k, KdbToNakagamiM(k));
    for (double g : {25.0, 30.0})
        for (double e : {0.0, 0.5, 1.0, 3.0, 10.0})
            std::printf("point_loss,%g,%g,%.12g,1e-9\n", e, g, PointingLossDb(e, 0.0, BeamwidthDeg(g)));
    for (double g : {25.0, 30.0})
        for (double s : {0.0, 1.0, 1.5, 3.0})
        {
            g_pointSigmaShipDeg = s; g_pointSigmaUavDeg = 0.0; g_gainKuShipDb = g;
            std::printf("mean_point,%g,%g,%.12g,1e-9\n", s, g, MeanPointingLossDb());
        }
    for (double K : {-100.0, 6.0, 10.0})
        for (double mean : {-5.0, 4.0, 10.0, 20.0, 40.0})
            for (double req : {5.0, 23.0})
            {
                const double m = KdbToNakagamiM(K);
                std::printf("outage,%g,%g,%.12g,%.12g,1e-6\n", mean, req, m, FadeOutageProb(m, mean - req));
            }
    return 0;
}
