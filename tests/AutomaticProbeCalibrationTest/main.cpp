#include <CalibrationInstructionTranslation/Calibration/AutomaticProbeCalibration.h>

#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace domain = smrobot::spray::rotationbody;

namespace
{
    constexpr double pi = 3.14159265358979323846;

    void require(bool condition, const char* message)
    {
        if(!condition) {
            throw std::runtime_error(message);
        }
    }

    domain::ProbeObservationList touchSphere(
        const domain::ProbePlan& plan,
        const Eigen::Vector3d& center,
        double radius,
        const Eigen::Vector3d& correction,
        double noiseMeters = 0.0)
    {
        domain::ProbeObservationList observations;
        for(const auto& target : plan.targets) {
            const Eigen::Matrix3d flangeRotation = target.approach.linear() *
                plan.initialFlangeFromTool.linear().transpose();
            const Eigen::Vector3d start = target.approach.translation() + flangeRotation * correction;
            const Eigen::Vector3d direction =
                (target.end.translation() - target.approach.translation()).normalized();
            const Eigen::Vector3d offset = start - center;
            const double b = offset.dot(direction);
            const double discriminant = b * b - offset.squaredNorm() + radius * radius;
            require(discriminant > 0.0, "Synthetic sphere search misses sphere.");
            const double travel = -b - std::sqrt(discriminant);
            require(travel > 0.0 && travel <
                (target.end.translation() - target.approach.translation()).norm(),
                "Synthetic sphere contact lies outside search segment.");
            domain::ProbeObservation observation;
            observation.targetIndex = target.index;
            observation.baseFromReportedTool = target.approach;
            observation.baseFromReportedTool.translation() += direction *
                (travel + noiseMeters * std::sin(target.index * 1.731));
            observations.push_back(std::move(observation));
        }
        return observations;
    }

    domain::CalibrationPointList touchCircle(
        const domain::ProbePlan& plan,
        const Eigen::Vector3d& center,
        double radius)
    {
        domain::CalibrationPointList points;
        for(const auto& target : plan.targets) {
            const Eigen::Vector2d start = (target.approach.translation() - center).head<2>();
            const Eigen::Vector2d direction =
                (target.end.translation() - target.approach.translation()).head<2>().normalized();
            const double b = start.dot(direction);
            const double discriminant = b * b - start.squaredNorm() + radius * radius;
            require(discriminant > 0.0, "Synthetic circle search misses circle.");
            const double travel = -b - std::sqrt(discriminant);
            require(travel > 0.0 && travel <
                (target.end.translation() - target.approach.translation()).norm(),
                "Synthetic circle contact lies outside search segment.");
            Eigen::Vector3d point = target.approach.translation();
            point.head<2>() += travel * direction;
            points.push_back(point);
        }
        return points;
    }

    void sphereCalibration()
    {
        Eigen::Isometry3d tool = Eigen::Isometry3d::Identity();
        tool.translation() = Eigen::Vector3d(0.032, -0.004, 0.230);
        tool.linear() = (Eigen::AngleAxisd(0.62, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(-0.27, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitX())).toRotationMatrix();
        domain::SphereProbeParameters parameters;
        parameters.predictedCenterBaseMeters = Eigen::Vector3d(1.100, -0.200, 0.500);
        parameters.calibrationBallRadiusMeters = 0.018;
        parameters.probeBallRadiusMeters = 0.003;
        parameters.safeZBaseMeters = 0.650;
        parameters.seedAngleRadians = 0.71;
        parameters.referenceToolOrientationBase = Eigen::Quaterniond(
            Eigen::AngleAxisd(pi, Eigen::Vector3d::UnitX()));
        domain::ProbeMotionParameters motion;
        const auto fixed = domain::AutomaticProbeCalibration::makeSpherePlan(parameters,
            domain::SphereProbePhase::FixedOrientation, tool, motion, 11);
        const auto varied = domain::AutomaticProbeCalibration::makeSpherePlan(parameters,
            domain::SphereProbePhase::VariedOrientation, tool, motion, 12);
        require(fixed.ok() && varied.ok(), "Sphere plans must succeed.");
        require(fixed.value.targets.size() == 13 && varied.value.targets.size() == 13,
            "Sphere phases must each contain the top and two half-circle latitude rings.");
        const Eigen::Vector3d actualCenter = parameters.predictedCenterBaseMeters +
            Eigen::Vector3d(0.0004, -0.0006, 0.0009);
        const Eigen::Vector3d correction(0.0012, -0.0008, 0.0017);
        const double effectiveRadius = parameters.calibrationBallRadiusMeters + parameters.probeBallRadiusMeters;
        const auto fixedObservations = touchSphere(fixed.value, actualCenter, effectiveRadius, correction);
        const auto variedObservations = touchSphere(varied.value, actualCenter, effectiveRadius, correction);
        const auto solved = domain::AutomaticProbeCalibration::solveSphereTcp(
            parameters, tool, fixedObservations, variedObservations);
        if(!solved) {
            std::cerr << solved.error.message << '\n';
        }
        require(solved.ok(), "Joint sphere TCP solve must succeed.");
        require((solved.value.tcpCorrectionFlangeMeters - correction).norm() < 1.0e-8,
            "Joint fit must recover flange-frame correction with nonidentity initial tool orientation.");
        require((solved.value.sphereCenterBaseMeters - actualCenter).norm() < 1.0e-8,
            "Joint fit must recover the true center, not the biased apparent first-phase center.");
        require((solved.value.flangeFromTool.linear() - tool.linear()).norm() < 1.0e-12,
            "Position-only calibration must preserve tool orientation.");
        require(solved.value.rank == 6 && solved.value.rmsResidualMeters < 1.0e-9,
            "Exact sphere geometry must produce a full-rank low-residual solve.");

        const auto noisy = domain::AutomaticProbeCalibration::solveSphereTcp(parameters, tool,
            touchSphere(fixed.value, actualCenter, effectiveRadius, correction, 0.000002),
            touchSphere(varied.value, actualCenter, effectiveRadius, correction, 0.000002));
        require(noisy.ok(), "Joint fit must tolerate micrometer contact noise.");
        require((noisy.value.tcpCorrectionFlangeMeters - correction).norm() < 0.00005,
            "TCP error from low contact noise must stay bounded.");

        const auto unobservable = domain::AutomaticProbeCalibration::solveSphereTcp(
            parameters, tool, fixedObservations, fixedObservations);
        require(!unobservable && unobservable.error.code == domain::PlanningErrorCode::SingularFit,
            "Unchanged tool orientations must be rejected as unobservable.");
        auto duplicate = variedObservations;
        duplicate[1].targetIndex = duplicate[0].targetIndex;
        require(!domain::AutomaticProbeCalibration::solveSphereTcp(parameters, tool, fixedObservations, duplicate),
            "Duplicate target indices must be rejected.");
        auto incomplete = variedObservations;
        incomplete.pop_back();
        require(!domain::AutomaticProbeCalibration::solveSphereTcp(parameters, tool, fixedObservations, incomplete),
            "An incomplete measurement phase must not be accepted as a complete sphere calibration.");
        auto corrupted = variedObservations;
        corrupted[5].baseFromReportedTool.translation().x() += 0.02;
        require(!domain::AutomaticProbeCalibration::solveSphereTcp(parameters, tool, fixedObservations, corrupted),
            "A gross inconsistent contact must fail the residual gate.");

        for(const auto& target : varied.value.targets) {
            require(std::abs(target.pre.translation().z() - parameters.safeZBaseMeters) < 1.0e-12,
                "All sphere transfers must occur at the chosen safe height.");
            const Eigen::Vector3d normal =
                (target.approach.translation() - parameters.predictedCenterBaseMeters).normalized();
            require((target.approach.linear().col(2) + normal).norm() < 1.0e-10,
                "Varied sphere tool Z must point inward.");
            require((target.end.translation() - parameters.predictedCenterBaseMeters).dot(normal) > 0.0,
                "Bounded sphere search must not cross the sphere center.");
        }
        parameters.safeZBaseMeters = actualCenter.z();
        require(!domain::AutomaticProbeCalibration::makeSpherePlan(parameters,
            domain::SphereProbePhase::FixedOrientation, tool, motion, 13),
            "A safe plane through the sphere must be rejected.");
    }

    void circleCalibration()
    {
        domain::CircleProbeParameters parameters;
        parameters.predictedCenterBaseMeters = Eigen::Vector3d(1.4, 0.2, 0.45);
        parameters.fixtureRadiusMeters = 0.120;
        parameters.probeBallRadiusMeters = 0.003;
        parameters.safeZBaseMeters = 0.65;
        parameters.seedAngleRadians = 1.1;
        domain::ProbeMotionParameters motion;
        const auto plan = domain::AutomaticProbeCalibration::makeCirclePlan(parameters,
            Eigen::Isometry3d::Identity(), motion, 25);
        require(plan.ok() && plan.value.targets.size() == 6, "Circle plan must contain exactly six probes.");
        auto tooFast = plan.value;
        tooFast.touchSpeedMetersPerSecond = 0.0101;
        require(!domain::AutomaticProbeCalibration::validatePlan(tooFast),
            "Host-side speed validation must match the RAPID controller limits.");
        auto unsafeRetreat = plan.value;
        unsafeRetreat.targets[2].pre.translation().x() += 0.01;
        require(!domain::AutomaticProbeCalibration::validatePlan(unsafeRetreat),
            "A sideward retreat below the shared safe height must be rejected.");
        const Eigen::Vector2d facing(std::cos(parameters.seedAngleRadians), std::sin(parameters.seedAngleRadians));
        for(const auto& target : plan.value.targets) {
            const Eigen::Vector3d radial = target.approach.translation() - parameters.predictedCenterBaseMeters;
            require(radial.head<2>().dot(facing) > 0.0,
                "All planned circle points must be on the reachable side.");
            require(std::abs(target.approach.translation().z() - parameters.predictedCenterBaseMeters.z()) < 1.0e-12 &&
                std::abs(target.end.translation().z() - parameters.predictedCenterBaseMeters.z()) < 1.0e-12,
                "All circle contacts must remain in one horizontal section.");
            require(std::abs(target.pre.translation().z() - parameters.safeZBaseMeters) < 1.0e-12,
                "Every circle change of point must retreat to the safe plane.");
        }
        const Eigen::Vector3d actualCenter = parameters.predictedCenterBaseMeters +
            Eigen::Vector3d(0.002, -0.0015, 0.0);
        const auto measured = touchCircle(plan.value, actualCenter,
            parameters.fixtureRadiusMeters + parameters.probeBallRadiusMeters);
        const auto result = domain::AutomaticProbeCalibration::solveCircle(measured, parameters.probeBallRadiusMeters);
        require(result.ok(), "Circle fit must succeed from miscentered radial searches.");
        require((result.value.fixtureFit.axisPointBaseMeters - actualCenter).norm() < 1.0e-9,
            "Probe ball compensation must preserve the measured circle center.");
        require(std::abs(result.value.fixtureFit.radiusMeters - parameters.fixtureRadiusMeters) < 1.0e-9,
            "External probing must subtract the probe ball radius exactly once.");
        require(std::abs(result.value.probeCenterFit.radiusMeters -
            parameters.fixtureRadiusMeters - parameters.probeBallRadiusMeters) < 1.0e-9,
            "Raw fit must retain the probe-center radius.");
        const auto existingFit = domain::WorkpieceCalibrationSolver::fitCircle2d(
            result.value.compensatedSurfacePointsBaseMeters);
        require(existingFit.ok() &&
            (existingFit.value.axisPointBaseMeters - actualCenter).norm() < 1.0e-9,
            "Compensated six-point output must be usable by the existing circle solver.");
        auto noisy = measured;
        for(std::size_t index = 0; index < noisy.size(); ++index) {
            noisy[index].x() += std::sin(index * 1.3) * 0.000002;
            noisy[index].y() += std::cos(index * 1.7) * 0.000002;
        }
        const auto noisyResult = domain::AutomaticProbeCalibration::solveCircle(noisy, parameters.probeBallRadiusMeters);
        require(noisyResult.ok() && noisyResult.value.probeCenterFit.rmsResidualMeters > 0.0 &&
            noisyResult.value.fixtureFit.rmsResidualMeters > 0.0,
            "Raw and compensated circle fits must both retain measured contact noise.");
        for(std::size_t index = 0; index < noisy.size(); ++index) {
            require(std::abs((noisy[index] - noisyResult.value.compensatedSurfacePointsBaseMeters[index]).norm() -
                parameters.probeBallRadiusMeters) < 1.0e-12,
                "Every compensated contact must move only by the probe radius, without ideal-circle projection.");
        }
        require((noisyResult.value.fixtureFit.axisPointBaseMeters - actualCenter).norm() < 0.00003,
            "Circle center must tolerate micrometer contact noise on a partial arc.");
        parameters.arcRadians = pi + 0.01;
        require(!domain::AutomaticProbeCalibration::makeCirclePlan(parameters,
            Eigen::Isometry3d::Identity(), motion, 26), "Arc beyond the reachable half circle must be rejected.");
    }
}

int main()
{
    try {
        sphereCalibration();
        circleCalibration();
        std::cout << "Automatic probe calibration geometry, observability, compensation and path checks passed.\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
