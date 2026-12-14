// Replication check for solo-collisions (leg-to-leg capsule self-collision).
//
// Generates (CppADCodeGen) and compiles on the fly the C code that returns the
// 24 leg-to-leg capsule distances of Solo12 as a function of the 12 joint angles,
// using the upstream tapeADCapsulesDistanceCheck() from
// src/autocollision-capsules-code-generation.hpp, then compares it against the
// hpp-fcl capsule distances computed by the upstream getSoloFCLResult() on
// random configurations. Prints "[demo] RESULT: PASS|FAIL".
//
// Usage: solo_autocollision_check [n_configs]   (run in a writable directory)
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "autocollision-fcl-check.hpp"

int main(int argc, char* argv[])
{
    int n_configs = 200;
    if (argc > 1) {
        std::istringstream ss(argv[1]);
        if (!(ss >> n_configs) || n_configs <= 0) {
            std::cerr << "Usage: " << argv[0] << " [n_configs>0]" << std::endl;
            return 2;
        }
    }
    std::srand(42);

    const char* urdf_env = std::getenv("SOLO12_URDF");
    const std::string urdf_filename = urdf_env ? urdf_env :
        "/opt/openrobots/share/example-robot-data/robots/solo_description/robots/solo12.urdf";
    pinocchio::Model rmodel;
    pinocchio::urdf::buildModel(urdf_filename, rmodel);
    pinocchio::Data rdata(rmodel);
    std::cout << "[demo] Solo12 model: nq=" << rmodel.nq << ", nframes=" << rmodel.nframes << std::endl;

    // Same capsule approximations as src/autocollision-codegen-solo.cpp
    Eigen::Vector3d ua(0.0, 0.0, 0.1), ub(0.0, 0.0, -0.1);
    Eigen::Vector3d la(0.0, 0.0, 0.07), lb(0.0, 0.0, -0.07);
    Capsule<double> caps[4] = {{ua, ub, 0.016}, {la, lb, 0.015},   // left upper, left lower
                               {ua, ub, 0.016}, {la, lb, 0.015}};  // right upper, right lower
    Capsule<ADScalar> adCaps[4];
    for (int k = 0; k < 4; k++) adCaps[k] = caps[k].cast<ADScalar>();

    // 24 pairs in the upstream order: FL-FR, FL-HL, FL-HR, FR-HL, FR-HR, HL-HR,
    // each as (U,U), (U,L), (L,U), (L,L).
    const std::string legs[4] = {"FL", "FR", "HL", "HR"};
    const std::string seg[2] = {"_UPPER_LEG", "_LOWER_LEG"};
    std::vector<std::pair<int, int> > framesPairs;
    std::vector<std::pair<Capsule<ADScalar>, Capsule<ADScalar> > > adCapsPairs;
    std::vector<std::pair<int, int> > fclIdx;  // indices in the 8x8 FCL matrix
    for (int l1 = 0; l1 < 4; l1++)
        for (int l2 = l1 + 1; l2 < 4; l2++)
            for (int s1 = 0; s1 < 2; s1++)
                for (int s2 = 0; s2 < 2; s2++) {
                    framesPairs.push_back(getFramesPair(legs[l1] + seg[s1], legs[l2] + seg[s2], rmodel));
                    const int c1 = (l1 % 2) * 2 + s1;  // FL/HL -> left, FR/HR -> right
                    const int c2 = (l2 % 2) * 2 + s2;
                    adCapsPairs.push_back(std::make_pair(adCaps[c1], adCaps[c2]));
                    fclIdx.push_back(std::make_pair(2 * l1 + s1, 2 * l2 + s2));
                }
    const int nb_pairs = static_cast<int>(framesPairs.size());

    // Code generation + on-the-fly compilation
    auto t0 = std::chrono::steady_clock::now();
    ADFun genFun = tapeADCapsulesDistanceCheck(rmodel, framesPairs.data(), adCapsPairs.data(), nb_pairs);
    generateCompileCLib("solo_autocollision", genFun);
    auto t1 = std::chrono::steady_clock::now();
    std::cout << "[demo] codegen + gcc compile of libCGsolo_autocollision.so: "
              << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << " ms" << std::endl;

    CppAD::cg::LinuxDynamicLib<double> dynamicLib(
        std::string("./libCGsolo_autocollision") + CppAD::cg::system::SystemInfo<>::DYNAMIC_LIB_EXTENSION);
    std::unique_ptr<CppAD::cg::GenericModel<double> > model = dynamicLib.model("solo_autocollision");

    Eigen::VectorXd q(rmodel.nq), y(nb_pairs);
    double max_err_sep = 0.0, max_err_all = 0.0, cg_ns = 0.0, fcl_ns = 0.0;
    long n_sep = 0, n_col_cg = 0, n_col_fcl = 0, n_disagree = 0, n_cfg_col = 0;
    for (int k = 0; k < n_configs; k++) {
        q = 3.1415 * Eigen::VectorXd::Random(rmodel.nq);

        auto a = std::chrono::steady_clock::now();
        model->ForwardZero(q, y);
        auto b = std::chrono::steady_clock::now();
        cg_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count();

        pinocchio::forwardKinematics(rmodel, rdata, q);
        pinocchio::updateFramePlacements(rmodel, rdata);
        pinocchio::GeometryModel gmodel;  // fresh: getSoloFCLResult adds geometries to it
        a = std::chrono::steady_clock::now();
        Eigen::Matrix<double, 8, 8> fcl = getSoloFCLResult(rmodel, gmodel, rdata, q, caps);
        b = std::chrono::steady_clock::now();
        fcl_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count();

        bool cfg_col = false;
        for (int p = 0; p < nb_pairs; p++) {
            const double d_cg = y[p];
            const double d_fcl = fcl(fclIdx[p].first, fclIdx[p].second);
            const bool col_cg = d_cg <= 0.0, col_fcl = d_fcl <= 1e-9;
            n_col_cg += col_cg;
            n_col_fcl += col_fcl;
            cfg_col = cfg_col || col_cg;
            if (col_cg != col_fcl) n_disagree++;
            const double err = std::abs(d_cg - d_fcl);
            max_err_all = std::max(max_err_all, err);
            if (!col_cg && !col_fcl) {
                n_sep++;
                max_err_sep = std::max(max_err_sep, err);
            }
        }
        n_cfg_col += cfg_col;
        if (k == 0) {
            std::cout << "[demo] config 0, first 4 pairs (FL-FR): codegen = "
                      << y.head(4).transpose() << " | FCL = " << fcl(0, 2) << " " << fcl(0, 3)
                      << " " << fcl(1, 2) << " " << fcl(1, 3) << std::endl;
        }
    }
    std::cout << "[demo] " << n_configs << " random configs x " << nb_pairs << " capsule pairs" << std::endl;
    std::cout << "[demo] configs with >=1 leg-leg collision (codegen): " << n_cfg_col << std::endl;
    std::cout << "[demo] colliding pairs: codegen " << n_col_cg << ", FCL " << n_col_fcl
              << ", status disagreements " << n_disagree << std::endl;
    std::cout << "[demo] max |codegen - FCL| on separated pairs (" << n_sep << "): " << max_err_sep << " m" << std::endl;
    std::cout << "[demo] max |codegen - FCL| on all pairs: " << max_err_all << " m" << std::endl;
    std::cout << "[demo] mean eval time: codegen (24 pairs) " << cg_ns / n_configs / 1000.0
              << " us, pinocchio+FCL " << fcl_ns / n_configs / 1000.0 << " us" << std::endl;

    const bool pass = n_sep > 0 && max_err_sep < 1e-6 && n_disagree == 0;
    std::cout << "[demo] RESULT: " << (pass ? "PASS" : "FAIL") << std::endl;
    return pass ? 0 : 1;
}
