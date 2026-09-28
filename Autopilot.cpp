// Prototype: integer control allocation for a simple airship using SCIP.
//
// Frame: x = forward, y = up, z = right. Center of mass at (0,0,0).
// Rotations use the right-hand rule: roll about x, pitch about z, yaw about y.
//
// Rows of A and b:
//   0 forward force   1 up force   2 sideways force
//   3 roll torque     4 pitch torque   5 yaw torque
//
// Build (SCIP installed system-wide):
//   g++ -std=c++17 -O2 allocator.cpp -o allocator -lscip
// If SCIP is somewhere custom, add -I<scip>/include -L<scip>/lib

#include <scip/scip.h>
#include <scip/scipdefplugins.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using Vec3 = std::array<double, 3>;

struct Actuator {
    std::string name;
    Vec3 pos;   // mount point relative to center of mass (m)
    Vec3 dir;   // direction of push for a positive command (unit vector)
};

constexpr int    ROWS           = 6;
constexpr double FORCE_PER_UNIT = 1.0;   // newtons per unit of command
constexpr int    CMD_MIN = -256, CMD_MAX = 256;

static const char* ROW_NAMES[ROWS] = { "forward", "up", "side", "roll", "pitch", "yaw" };

static Vec3 cross(const Vec3& a, const Vec3& b) {
    return { a[1] * b[2] - a[2] * b[1],
             a[2] * b[0] - a[0] * b[2],
             a[0] * b[1] - a[1] * b[0] };
}

// One column of A: the force and torque produced by one unit of this actuator's command.
static std::array<double, ROWS> column(const Actuator& a) {
    Vec3 f = { a.dir[0] * FORCE_PER_UNIT, a.dir[1] * FORCE_PER_UNIT, a.dir[2] * FORCE_PER_UNIT };
    Vec3 t = cross(a.pos, f);                        // torque = r x F
    return { f[0], f[1], f[2], t[0], t[2], t[1] };   // roll = x, pitch = z, yaw = y
}

// Finds integer commands u minimizing sum_i w_i * |A_i . u - b_i|.
static SCIP_RETCODE solve(const std::vector<Actuator>& acts,
                          const std::array<double, ROWS>& b,
                          const std::array<double, ROWS>& w,
                          double timeLimitSec,
                          std::vector<int>& cmdOut)
{
    const int n = (int)acts.size();
    std::vector<std::array<double, ROWS>> A(n);
    for (int j = 0; j < n; ++j) A[j] = column(acts[j]);

    SCIP* scip = nullptr;
    SCIP_CALL( SCIPcreate(&scip) );
    SCIP_CALL( SCIPincludeDefaultPlugins(scip) );
    SCIP_CALL( SCIPcreateProbBasic(scip, "allocation") );
    SCIP_CALL( SCIPsetIntParam(scip, "display/verblevel", 0) );        // quiet
    SCIP_CALL( SCIPsetIntParam(scip, "timing/clocktype", 2) );         // wall clock
    SCIP_CALL( SCIPsetRealParam(scip, "limits/time", timeLimitSec) );

    // Actuator commands: integers in [CMD_MIN, CMD_MAX]
    std::vector<SCIP_VAR*> u(n);
    for (int j = 0; j < n; ++j) {
        SCIP_CALL( SCIPcreateVarBasic(scip, &u[j], acts[j].name.c_str(),
                                      CMD_MIN, CMD_MAX, 0.0, SCIP_VARTYPE_INTEGER) );
        SCIP_CALL( SCIPaddVar(scip, u[j]) );
    }

    // Each row: A_i . u - over_i + under_i = b_i, with over/under costing w_i each
    for (int i = 0; i < ROWS; ++i) {
        std::string s = std::to_string(i);
        SCIP_VAR *over, *under;
        SCIP_CALL( SCIPcreateVarBasic(scip, &over,  ("over"  + s).c_str(),
                                      0.0, SCIPinfinity(scip), w[i], SCIP_VARTYPE_CONTINUOUS) );
        SCIP_CALL( SCIPcreateVarBasic(scip, &under, ("under" + s).c_str(),
                                      0.0, SCIPinfinity(scip), w[i], SCIP_VARTYPE_CONTINUOUS) );
        SCIP_CALL( SCIPaddVar(scip, over) );
        SCIP_CALL( SCIPaddVar(scip, under) );

        SCIP_CONS* row;
        SCIP_CALL( SCIPcreateConsBasicLinear(scip, &row, ("row" + s).c_str(),
                                             0, nullptr, nullptr, b[i], b[i]) );
        for (int j = 0; j < n; ++j) {
            if (A[j][i] != 0.0) {
                SCIP_CALL( SCIPaddCoefLinear(scip, row, u[j], A[j][i]) );
            }
        }
        SCIP_CALL( SCIPaddCoefLinear(scip, row, over,  -1.0) );
        SCIP_CALL( SCIPaddCoefLinear(scip, row, under,  1.0) );
        SCIP_CALL( SCIPaddCons(scip, row) );

        SCIP_CALL( SCIPreleaseCons(scip, &row) );
        SCIP_CALL( SCIPreleaseVar(scip, &over) );
        SCIP_CALL( SCIPreleaseVar(scip, &under) );
    }

    SCIP_CALL( SCIPsolve(scip) );

    cmdOut.assign(n, 0);
    SCIP_SOL* sol = SCIPgetBestSol(scip);
    if (sol) {
        for (int j = 0; j < n; ++j)
            cmdOut[j] = (int)std::lround(SCIPgetSolVal(scip, sol, u[j]));
    }

    std::printf("Status: %s, solve time: %.2f ms\n",
                SCIPgetStatus(scip) == SCIP_STATUS_OPTIMAL ? "optimal" : "stopped early (best found)",
                1000.0 * SCIPgetSolvingTime(scip));

    for (auto*& v : u) SCIP_CALL( SCIPreleaseVar(scip, &v) );
    SCIP_CALL( SCIPfree(&scip) );
    return SCIP_OKAY;
}

int main() {
    const double r = 1.0;   // corners at (+-1, 0, +-1): sqrt(2) from center

    std::vector<Actuator> acts = {
        //  name                 position        push direction
        { "prop_front_right", { +r, 0, +r }, { 0, 1, 0 } },
        { "prop_front_left",  { +r, 0, -r }, { 0, 1, 0 } },
        { "prop_back_right",  { -r, 0, +r }, { 0, 1, 0 } },
        { "prop_back_left",   { -r, 0, -r }, { 0, 1, 0 } },
        { "rear_thruster",    { -r, 0,  0 }, { 1, 0, 0 } },
        // Uncomment for yaw and sideways control:
        // { "nose_side",     { +r, 0,  0 }, { 0, 0, 1 } },
        // { "tail_side",     { -r, 0,  0 }, { 0, 0, 1 } },
    };

    // Desired push (no PID yet, typed in directly). Try forward = 1000
    // to see the rear thruster max out at 256.
    //                               fwd   up  side roll pitch yaw
    std::array<double, ROWS> b = {  100,  50,   0,   0,   0,   5 };
    std::array<double, ROWS> w = {    1,   1,   1,   1,   1,   1 };

    // Show A so you can see what each actuator does per unit of command
    std::printf("A:\n%-8s", "");
    for (const auto& a : acts) std::printf(" %17s", a.name.c_str());
    std::printf("\n");
    for (int i = 0; i < ROWS; ++i) {
        std::printf("%-8s", ROW_NAMES[i]);
        for (const auto& a : acts) std::printf(" %17.2f", column(a)[i]);
        std::printf("\n");
    }
    std::printf("\n");

    std::vector<int> cmd;
    SCIP_RETCODE rc = solve(acts, b, w, 0.05, cmd);   // 50 ms limit
    if (rc != SCIP_OKAY) {
        SCIPprintError(rc);
        return 1;
    }

    std::printf("\nCommands:\n");
    for (size_t j = 0; j < acts.size(); ++j)
        std::printf("  %-17s %5d\n", acts[j].name.c_str(), cmd[j]);

    std::printf("\n%-8s %10s %10s\n", "", "desired", "achieved");
    for (int i = 0; i < ROWS; ++i) {
        double got = 0.0;
        for (size_t j = 0; j < acts.size(); ++j) got += column(acts[j])[i] * cmd[j];
        std::printf("%-8s %10.2f %10.2f\n", ROW_NAMES[i], b[i], got);
    }
    return 0;
}