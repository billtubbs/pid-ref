/**
 * @file test_cpp_pid.cpp
 * @brief Unit tests for C++ PID controller
 *
 * Tests the C++ PID controller implementation using the same I/O data
 * CSV files as the Python tests for cross-validation.
 *
 * Uses Catch2 testing framework (v2.x single-header version).
 * Download from: https://github.com/catchorg/Catch2/releases/tag/v2.13.10
 */

#define CATCH_CONFIG_MAIN
#include "catch.hpp"

#include "../cpp/pid.h"
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>
#include <limits>

/**
 * @brief Structure to hold controller configuration
 */
struct ControllerConfig {
    std::string description;
    double kp;
    double ki;
    double kd;
    double umin;
    double umax;
};

/**
 * @brief Structure to hold I/O data for one time step
 */
struct IODataRow {
    double r;
    double y;
    double uff;
    double uman;
    double utrack;
    double Tx;
    bool auto_mode;
    bool track;
    double u;  // Expected output
};

/**
 * @brief Parse a boolean value from CSV string
 */
bool parse_bool(const std::string& str) {
    std::string lower = str;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    return (lower == "true");
}

/**
 * @brief Load complete I/O data from CSV file
 *
 * Expected CSV columns: r, y, uff, uman, utrack, Tx, auto, track, u
 *
 * @param filepath Path to CSV file
 * @return Vector of IODataRow structures
 */
std::vector<IODataRow> load_io_data(const std::string& filepath) {
    std::vector<IODataRow> data;
    std::ifstream file(filepath);

    if (!file.is_open()) {
        throw std::runtime_error("Could not open file: " + filepath);
    }

    std::string line;
    // Skip header
    std::getline(file, line);

    // Read data rows
    while (std::getline(file, line)) {
        std::istringstream ss(line);
        std::string token;
        IODataRow row;

        // Parse CSV columns
        std::getline(ss, token, ',');
        row.r = std::stod(token);

        std::getline(ss, token, ',');
        row.y = std::stod(token);

        std::getline(ss, token, ',');
        row.uff = std::stod(token);

        std::getline(ss, token, ',');
        row.uman = std::stod(token);

        std::getline(ss, token, ',');
        row.utrack = std::stod(token);

        std::getline(ss, token, ',');
        row.Tx = std::stod(token);

        std::getline(ss, token, ',');
        row.auto_mode = parse_bool(token);

        std::getline(ss, token, ',');
        row.track = parse_bool(token);

        std::getline(ss, token, ',');
        row.u = std::stod(token);

        data.push_back(row);
    }

    return data;
}

/**
 * @brief Run PID controller test with I/O data
 *
 * @param config Controller configuration
 * @param io_data_file Path to I/O data CSV file
 */
void test_pid_with_io_data(
    const ControllerConfig& config,
    const std::string& io_data_file) {

    // Load I/O data
    std::vector<IODataRow> data = load_io_data(io_data_file);
    REQUIRE(data.size() > 0);

    // Create controller
    PIDController controller(
        config.kp,
        config.ki,
        config.kd,
        10.0,  // TfTs
        config.umin,
        config.umax
    );

    // Run controller with inputs from CSV
    for (size_t i = 0; i < data.size(); ++i) {
        const IODataRow& row = data[i];

        double u = controller(
            row.r,
            row.y,
            row.uff,
            row.uman,
            row.utrack,
            row.Tx,
            row.track,
            row.auto_mode
        );

        // Verify output matches expected value
        // Use relative and absolute tolerance matching Python tests
        double abs_diff = std::abs(u - row.u);
        double rel_diff = std::abs(abs_diff / row.u);

        INFO("Step " << i << ": expected=" << row.u
             << ", actual=" << u << ", diff=" << abs_diff);

        // Check within tolerance (rtol=1e-10, atol=1e-12)
        bool within_tolerance =
            (abs_diff < 1e-12) || (rel_diff < 1e-10);

        REQUIRE(within_tolerance);
    }
}

// Test case definitions matching Python test_cases.yaml
TEST_CASE("P controller with step reference", "[P_step]") {
    ControllerConfig config = {
        "P-only controller",
        1.0,  // kp
        0.0,  // ki
        0.0,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config, "data/P_step.csv");
}

TEST_CASE("PI controller with step reference", "[PI_step]") {
    ControllerConfig config = {
        "PI controller",
        1.0,  // kp
        0.5,  // ki
        0.0,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config, "data/PI_step.csv");
}

TEST_CASE("PID controller with step reference", "[PID_step]") {
    ControllerConfig config = {
        "PID controller",
        1.0,  // kp
        0.5,  // ki
        0.1,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config, "data/PID_step.csv");
}

TEST_CASE("PID with irregular time intervals (adaptive timing)",
          "[PID_step_irregular_time]") {
    ControllerConfig config = {
        "PID controller",
        1.0,  // kp
        0.5,  // ki
        0.1,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config,
                          "data/PID_step_irregular_time.csv");
}

TEST_CASE("PID with saturation (anti-windup)", "[PID_antiwindup_step]") {
    ControllerConfig config = {
        "PID with tight saturation",
        2.0,  // kp
        1.0,  // ki
        0.2,  // kd
        -3.0,  // umin
        3.0   // umax
    };

    test_pid_with_io_data(config, "data/PID_antiwindup_step.csv");
}

TEST_CASE("PI controller with manual mode switching",
          "[PI_switch_manual]") {
    ControllerConfig config = {
        "PI controller",
        1.0,  // kp
        0.5,  // ki
        0.0,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config, "data/PI_switch_manual.csv");
}

TEST_CASE("PI controller with tracking mode", "[PI_switch_track]") {
    ControllerConfig config = {
        "PI controller",
        1.0,  // kp
        0.5,  // ki
        0.0,  // kd
        -10.0,  // umin
        10.0   // umax
    };

    test_pid_with_io_data(config, "data/PI_switch_track.csv");
}

// NaN inputs
//
// The reference implementation does not specify how NaN inputs are
// handled. This repository follows the pseudo-code as written: a NaN in
// any input that the output depends on gives a NaN output in that step,
// the internal state may be corrupted afterwards, and reset() must be
// called before the controller is used again.

namespace {

const double NaN = std::numeric_limits<double>::quiet_NaN();

PIDController make_nan_test_controller(bool p_only) {
    return p_only ? PIDController(1.0, 0.0, 0.0, 10.0, -10.0, 10.0)
                  : PIDController(1.0, 0.5, 0.1, 10.0, -10.0, 10.0);
}

std::vector<double> run_normal_steps(PIDController& controller, int n = 3) {
    std::vector<double> outputs;
    for (int k = 0; k < n; ++k) {
        outputs.push_back(controller(1.0, 0.1 * k));
    }
    return outputs;
}

}  // namespace

TEST_CASE("NaN input gives NaN output", "[nan]") {
    for (bool p_only : {false, true}) {
        INFO("controller: " << (p_only ? "P" : "PID"));
        // Arguments: r, y, uff, uman, utrack, Tx, track, auto_mode
        PIDController c1 = make_nan_test_controller(p_only);
        run_normal_steps(c1);
        CHECK(std::isnan(c1(NaN, 0.5, 0.0, 0.0, 0.0, 1.0, false, true)));  // r

        PIDController c2 = make_nan_test_controller(p_only);
        run_normal_steps(c2);
        CHECK(std::isnan(c2(1.0, NaN, 0.0, 0.0, 0.0, 1.0, false, true)));  // y

        PIDController c3 = make_nan_test_controller(p_only);
        run_normal_steps(c3);
        CHECK(std::isnan(c3(1.0, 0.5, NaN, 0.0, 0.0, 1.0, false, true)));  // uff

        PIDController c4 = make_nan_test_controller(p_only);
        run_normal_steps(c4);
        CHECK(std::isnan(c4(1.0, 0.5, 0.0, 0.0, 0.0, NaN, false, true)));  // Tx

        PIDController c5 = make_nan_test_controller(p_only);
        run_normal_steps(c5);
        CHECK(std::isnan(c5(1.0, 0.5, 0.0, 0.0, NaN, 1.0, true, true)));   // utrack

        PIDController c6 = make_nan_test_controller(p_only);
        run_normal_steps(c6);
        CHECK(std::isnan(c6(1.0, 0.5, 0.0, NaN, 0.0, 1.0, false, false))); // uman
    }
}

TEST_CASE("NaN measurement in manual mode", "[nan]") {
    // In manual mode the output is uman, so a NaN measurement doesn't
    // affect it (although it still enters the filter state)
    PIDController controller = make_nan_test_controller(false);
    run_normal_steps(controller);
    REQUIRE(controller(1.0, NaN, 0.0, 2.0, 0.0, 1.0, false, false) == 2.0);
}

TEST_CASE("Unused NaN tracking signal", "[nan]") {
    PIDController controller = make_nan_test_controller(false);
    run_normal_steps(controller);
    REQUIRE_FALSE(std::isnan(controller(1.0, 0.5, 0.0, 0.0, NaN, 1.0, false, true)));
}

TEST_CASE("NaN measurement persists", "[nan]") {
    // Documents the current behaviour, which is not part of the contract:
    // later outputs are NaN even after valid measurements return
    PIDController controller = make_nan_test_controller(false);
    run_normal_steps(controller);
    controller(1.0, NaN);
    for (double u : run_normal_steps(controller)) {
        CHECK(std::isnan(u));
    }
}

TEST_CASE("reset() after NaN", "[nan]") {
    for (bool p_only : {false, true}) {
        INFO("controller: " << (p_only ? "P" : "PID"));
        PIDController controller = make_nan_test_controller(p_only);
        run_normal_steps(controller);
        controller(1.0, NaN);
        controller.reset();
        PIDController fresh = make_nan_test_controller(p_only);
        REQUIRE(run_normal_steps(controller) == run_normal_steps(fresh));
    }
}
