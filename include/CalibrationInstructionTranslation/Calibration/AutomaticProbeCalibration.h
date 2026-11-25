#pragma once

#include <CalibrationInstructionTranslation/Calibration/WorkpieceCalibration.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/StdVector>

#include <cstdint>
#include <string>
#include <vector>

namespace smrobot::spray::rotationbody
{
    // All lengths and linear speeds in this API are meters and meters/second.
    struct ProbeMotionParameters
    {
        double approachClearanceMeters{ 0.01 };
        double searchOvertravelMeters{ 0.005 };
        double fastSpeedMetersPerSecond{ 0.03 };
        double touchSpeedMetersPerSecond{ 0.001 };
        std::string diSignalName{ "cetou" };
        int activeLevel{ 1 };
    };

    struct ProbeTarget
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        int index{ 0 }; // One-based protocol index; never compact missing hits.
        Eigen::Isometry3d pre = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d approach = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d end = Eigen::Isometry3d::Identity();
    };

    struct ProbePlan
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        std::uint32_t sessionId{ 0 };
        std::vector<ProbeTarget, Eigen::aligned_allocator<ProbeTarget>> targets;
        Eigen::Isometry3d initialFlangeFromTool = Eigen::Isometry3d::Identity();
        double fastSpeedMetersPerSecond{ 0.03 };
        double touchSpeedMetersPerSecond{ 0.001 };
        std::string diSignalName{ "cetou" };
        int activeLevel{ 1 };
    };

    enum class SphereProbePhase { FixedOrientation, VariedOrientation };

    struct SphereProbeParameters
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d predictedCenterBaseMeters = Eigen::Vector3d::Zero();
        double calibrationBallRadiusMeters{ 0.02 };
        double probeBallRadiusMeters{ 0.002 };
        double safeZBaseMeters{ 0.1 };
        double seedAngleRadians{ 0.0 };
        double arcRadians{ 2.6179938779914944 }; // 150 degrees, <= pi.
        int pointsPerLatitude{ 6 };
        Eigen::Quaterniond referenceToolOrientationBase = Eigen::Quaterniond::Identity();
    };

    struct CircleProbeParameters
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d predictedCenterBaseMeters = Eigen::Vector3d::Zero();
        double fixtureRadiusMeters{ 0.1 };
        double probeBallRadiusMeters{ 0.002 };
        double safeZBaseMeters{ 0.1 };
        double seedAngleRadians{ 0.0 };
        double arcRadians{ 2.6179938779914944 };
        Eigen::Quaterniond referenceToolOrientationBase = Eigen::Quaterniond::Identity();
    };

    struct ProbeObservation
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        int targetIndex{ 0 };
        // CRobT with the unchanged initial tool, in robot base coordinates.
        Eigen::Isometry3d baseFromReportedTool = Eigen::Isometry3d::Identity();
    };

    using ProbeObservationList = std::vector<
        ProbeObservation, Eigen::aligned_allocator<ProbeObservation>>;

    struct ProbeFitLimits
    {
        double maximumRmsResidualMeters{ 0.0005 };
        double maximumResidualMeters{ 0.0015 };
        double maximumConditionNumber{ 100000.0 };
        double maximumTcpCorrectionMeters{ 0.05 };
        double axialPlaneToleranceMeters{ 0.0001 };
    };

    struct SphereTcpCalibrationResult
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Isometry3d flangeFromTool = Eigen::Isometry3d::Identity();
        Eigen::Vector3d sphereCenterBaseMeters = Eigen::Vector3d::Zero();
        Eigen::Vector3d tcpCorrectionFlangeMeters = Eigen::Vector3d::Zero();
        double rmsResidualMeters{ 0.0 };
        double maximumResidualMeters{ 0.0 };
        double conditionNumber{ 0.0 };
        int rank{ 0 };
        int iterations{ 0 };
    };

    struct CircleProbeCalibrationResult
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        CalibrationAxisFit probeCenterFit;
        CalibrationAxisFit fixtureFit;
        CalibrationPointList compensatedSurfacePointsBaseMeters;
    };

    class AutomaticProbeCalibration final
    {
    public:
        static PlanningResult<ProbePlan> makeSpherePlan(
            const SphereProbeParameters& parameters,
            SphereProbePhase phase,
            const Eigen::Isometry3d& initialFlangeFromTool,
            const ProbeMotionParameters& motion,
            std::uint32_t sessionId);

        static PlanningResult<ProbePlan> makeCirclePlan(
            const CircleProbeParameters& parameters,
            const Eigen::Isometry3d& initialFlangeFromTool,
            const ProbeMotionParameters& motion,
            std::uint32_t sessionId);

        static PlanningResult<void> validatePlan(const ProbePlan& plan);

        static PlanningResult<SphereTcpCalibrationResult> solveSphereTcp(
            const SphereProbeParameters& parameters,
            const Eigen::Isometry3d& initialFlangeFromTool,
            const ProbeObservationList& fixedOrientationObservations,
            const ProbeObservationList& variedOrientationObservations,
            const ProbeFitLimits& limits = {});

        static PlanningResult<CircleProbeCalibrationResult> solveCircle(
            const CalibrationPointList& measuredProbeCentersBaseMeters,
            double probeBallRadiusMeters,
            const ProbeFitLimits& limits = {});
    };
}
