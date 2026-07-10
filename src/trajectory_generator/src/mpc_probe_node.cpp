#include "trajectory_generator/model_predictive_control.h"

#include <Eigen/Eigen>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace
{
struct ProbeCase
{
    std::string name;
    Eigen::Vector3d offset;
};

struct ProbeResult
{
    ProbeCase test_case;
    double thrust{std::numeric_limits<double>::quiet_NaN()};
    double normalized_thrust{std::numeric_limits<double>::quiet_NaN()};
    Eigen::Vector3d body_rate{Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
    bool finite{false};
};

ReferenceTrajectory make_reference(const Eigen::Vector3d &target_pos)
{
    ReferenceTrajectory ref(20, 0.04);
    for (int i = 0; i < ref.N; ++i)
    {
        ref.setPoint(i, target_pos, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    }
    return ref;
}

bool finite_result(const ProbeResult &result)
{
    return std::isfinite(result.thrust) &&
           std::isfinite(result.normalized_thrust) &&
           result.body_rate.allFinite();
}

const ProbeResult *find_result(const std::vector<ProbeResult> &results, const std::string &name)
{
    for (const auto &result : results)
    {
        if (result.test_case.name == name)
        {
            return &result;
        }
    }
    return nullptr;
}

bool opposite_sign(double a, double b, double eps = 1e-5)
{
    return std::abs(a) > eps && std::abs(b) > eps && ((a > 0.0) != (b > 0.0));
}

std::string pass_fail(bool ok)
{
    return ok ? "PASS" : "FAIL";
}
} // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("mpc_probe_node");

    const Eigen::Vector3d current_pos(0.0, 0.0, 0.8);
    const Eigen::Vector3d current_vel = Eigen::Vector3d::Zero();
    const Eigen::Vector3d current_euler = Eigen::Vector3d::Zero();
    const double offset_m = node->declare_parameter<double>("offset_m", 0.1);
    const double hover_thrust_norm = node->declare_parameter<double>("hover_thrust_norm", 0.48);
    const int solve_iterations = node->declare_parameter<int>("solve_iterations", 10);

    const std::vector<ProbeCase> cases = {
        {"+x", Eigen::Vector3d(offset_m, 0.0, 0.0)},
        {"-x", Eigen::Vector3d(-offset_m, 0.0, 0.0)},
        {"+y", Eigen::Vector3d(0.0, offset_m, 0.0)},
        {"-y", Eigen::Vector3d(0.0, -offset_m, 0.0)},
        {"+z", Eigen::Vector3d(0.0, 0.0, offset_m)},
        {"-z", Eigen::Vector3d(0.0, 0.0, -offset_m)},
    };

    std::vector<ProbeResult> results;
    results.reserve(cases.size());

    for (const auto &test_case : cases)
    {
        ProbeResult result;
        result.test_case = test_case;

        try
        {
            auto mpc = std::make_unique<MPCController>(node);
            mpc->setReferenceTrajectory(make_reference(current_pos + test_case.offset));
            for (int iter = 0; iter < solve_iterations; ++iter)
            {
                mpc->computeControl(current_pos, current_vel, current_euler, result.thrust, result.body_rate);
            }
            result.normalized_thrust = (result.thrust / (mpc->mass_ * mpc->g_)) * hover_thrust_norm;
            result.finite = finite_result(result);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(node->get_logger(), "Case %s failed: %s", test_case.name.c_str(), e.what());
            result.finite = false;
        }

        results.push_back(result);
    }

    std::cout << "\nMPC offline axis probe\n";
    std::cout << "current_pos = [0, 0, 0.8], offset = " << offset_m << " m\n\n";
    std::cout << "solve_iterations per case = " << solve_iterations << "\n\n";
    std::cout << std::left << std::setw(8) << "case"
              << std::right << std::setw(12) << "thrust_N"
              << std::setw(12) << "thr_norm"
              << std::setw(14) << "wx"
              << std::setw(14) << "wy"
              << std::setw(14) << "wz"
              << std::setw(10) << "finite"
              << "\n";

    for (const auto &result : results)
    {
        std::cout << std::left << std::setw(8) << result.test_case.name
                  << std::right << std::fixed << std::setprecision(5)
                  << std::setw(12) << result.thrust
                  << std::setw(12) << result.normalized_thrust
                  << std::setw(14) << result.body_rate(0)
                  << std::setw(14) << result.body_rate(1)
                  << std::setw(14) << result.body_rate(2)
                  << std::setw(10) << (result.finite ? "yes" : "no")
                  << "\n";
    }

    const auto *px = find_result(results, "+x");
    const auto *nx = find_result(results, "-x");
    const auto *py = find_result(results, "+y");
    const auto *ny = find_result(results, "-y");
    const auto *pz = find_result(results, "+z");
    const auto *nz = find_result(results, "-z");

    const bool finite_all = std::all_of(results.begin(), results.end(), [](const ProbeResult &r) {
        return r.finite;
    });
    const bool x_pair_opposes = px && nx &&
        (opposite_sign(px->body_rate(0), nx->body_rate(0)) ||
         opposite_sign(px->body_rate(1), nx->body_rate(1)));
    const bool y_pair_opposes = py && ny &&
        (opposite_sign(py->body_rate(0), ny->body_rate(0)) ||
         opposite_sign(py->body_rate(1), ny->body_rate(1)));
    const bool z_thrust_ok = pz && nz && px && pz->thrust > px->thrust && nz->thrust < px->thrust;

    std::cout << "\nChecks\n";
    std::cout << "finite outputs: " << pass_fail(finite_all) << "\n";
    std::cout << "+x/-x horizontal control sign opposes: " << pass_fail(x_pair_opposes) << "\n";
    std::cout << "+y/-y horizontal control sign opposes: " << pass_fail(y_pair_opposes) << "\n";
    std::cout << "+z/-z thrust ordering: " << pass_fail(z_thrust_ok) << "\n";

    std::cout << "\nInterpretation\n";
    if (!finite_all || !x_pair_opposes || !y_pair_opposes || !z_thrust_ok)
    {
        std::cout << "FAIL: suspect MPC model/reference coordinate or solver setup before testing MAVROS/PX4.\n";
    }
    else
    {
        std::cout << "PASS: MPC output is internally direction-sensitive; if SITL still fails, suspect MAVROS/PX4 body-rate mapping.\n";
    }

    rclcpp::shutdown();
    return (finite_all && x_pair_opposes && y_pair_opposes && z_thrust_ok) ? 0 : 2;
}
