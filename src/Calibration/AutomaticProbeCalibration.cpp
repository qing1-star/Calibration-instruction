#include <CalibrationInstructionTranslation/Calibration/AutomaticProbeCalibration.h>

#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace smrobot::spray::rotationbody
{
    namespace
    {
        constexpr double pi = 3.14159265358979323846;
        constexpr double geometricEpsilon = 1.0e-10;
        using Vector6 = Eigen::Matrix<double, 6, 1>;
        using Matrix6 = Eigen::Matrix<double, 6, 6>;

        bool positive(double value)
        {
            return std::isfinite(value) && value > 0.0;
        }

        bool rigid(const Eigen::Isometry3d& transform)
        {
            const Eigen::Matrix3d rotation = transform.linear();
            return transform.matrix().allFinite() &&
                (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1.0e-6 &&
                std::abs(rotation.determinant() - 1.0) < 1.0e-6 &&
                (transform.matrix().row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() < 1.0e-9;
        }

        bool validOrientation(const Eigen::Quaterniond& orientation)
        {
            return orientation.coeffs().allFinite() && orientation.norm() > 1.0e-10;
        }

        bool validMotion(const ProbeMotionParameters& motion)
        {
            if(!positive(motion.approachClearanceMeters) ||
                !positive(motion.searchOvertravelMeters) ||
                !positive(motion.fastSpeedMetersPerSecond) ||
                !positive(motion.touchSpeedMetersPerSecond) ||
                motion.fastSpeedMetersPerSecond > 0.1 ||
                motion.touchSpeedMetersPerSecond > 0.01 ||
                motion.touchSpeedMetersPerSecond > motion.fastSpeedMetersPerSecond ||
                (motion.activeLevel != 0 && motion.activeLevel != 1) ||
                motion.diSignalName.empty() || motion.diSignalName.size() > 32) {
                return false;
            }
            for(char ch : motion.diSignalName) {
                if(!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                    (ch >= '0' && ch <= '9') || ch == '_')) {
                    return false;
                }
            }
            return !((motion.diSignalName.front() >= '0') &&
                (motion.diSignalName.front() <= '9'));
        }

        bool validArc(double seedAngle, double arc)
        {
            return std::isfinite(seedAngle) && positive(arc) && arc <= pi + 1.0e-12;
        }

        bool validLimits(const ProbeFitLimits& limits)
        {
            return positive(limits.maximumRmsResidualMeters) &&
                positive(limits.maximumResidualMeters) &&
                limits.maximumConditionNumber > 1.0 &&
                std::isfinite(limits.maximumConditionNumber) &&
                positive(limits.maximumTcpCorrectionMeters) &&
                std::isfinite(limits.axialPlaneToleranceMeters) &&
                limits.axialPlaneToleranceMeters >= 0.0;
        }

        ProbePlan newPlan(
            const Eigen::Isometry3d& initialFlangeFromTool,
            const ProbeMotionParameters& motion,
            std::uint32_t sessionId)
        {
            ProbePlan plan;
            plan.sessionId = sessionId;
            plan.initialFlangeFromTool = initialFlangeFromTool;
            plan.fastSpeedMetersPerSecond = motion.fastSpeedMetersPerSecond;
            plan.touchSpeedMetersPerSecond = motion.touchSpeedMetersPerSecond;
            plan.diSignalName = motion.diSignalName;
            plan.activeLevel = motion.activeLevel;
            return plan;
        }

        Eigen::Matrix3d inwardOrientation(
            const Eigen::Vector3d& outwardNormal,
            const Eigen::Matrix3d& reference)
        {
            const Eigen::Vector3d z = -outwardNormal;
            Eigen::Vector3d x = reference.col(0) - z * reference.col(0).dot(z);
            if(x.norm() < 0.05) {
                x = reference.col(1) - z * reference.col(1).dot(z);
            }
            x.normalize();
            Eigen::Matrix3d rotation;
            rotation.col(0) = x;
            rotation.col(1) = z.cross(x).normalized();
            rotation.col(2) = z;
            return rotation;
        }

        void addTarget(
            ProbePlan& plan,
            const Eigen::Vector3d& center,
            double effectiveRadius,
            const Eigen::Vector3d& outwardNormal,
            double safeZ,
            const Eigen::Matrix3d& rotation,
            const ProbeMotionParameters& motion)
        {
            ProbeTarget target;
            target.index = static_cast<int>(plan.targets.size()) + 1;
            target.approach.linear() = rotation;
            target.end.linear() = rotation;
            target.approach.translation() = center +
                (effectiveRadius + motion.approachClearanceMeters) * outwardNormal;
            target.end.translation() = center +
                (effectiveRadius - motion.searchOvertravelMeters) * outwardNormal;
            target.pre = target.approach;
            target.pre.translation().z() = safeZ;
            plan.targets.push_back(std::move(target));
        }

        bool observationsValid(const ProbeObservationList& observations, std::size_t expectedCount)
        {
            if(observations.size() != expectedCount) {
                return false;
            }
            std::set<int> indices;
            for(const ProbeObservation& observation : observations) {
                if(observation.targetIndex < 1 ||
                    observation.targetIndex > static_cast<int>(expectedCount) ||
                    !indices.insert(observation.targetIndex).second ||
                    !rigid(observation.baseFromReportedTool)) {
                    return false;
                }
            }
            return true;
        }

        bool sphereSeed(
            const ProbeObservationList& observations,
            Eigen::Vector3d& center)
        {
            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for(const auto& observation : observations) {
                mean += observation.baseFromReportedTool.translation();
            }
            mean /= static_cast<double>(observations.size());
            Eigen::MatrixXd design(observations.size(), 4);
            Eigen::VectorXd rightHandSide(observations.size());
            for(std::size_t row = 0; row < observations.size(); ++row) {
                const Eigen::Vector3d point =
                    observations[row].baseFromReportedTool.translation() - mean;
                design.row(static_cast<Eigen::Index>(row)) << 2.0 * point.transpose(), 1.0;
                rightHandSide(static_cast<Eigen::Index>(row)) = point.squaredNorm();
            }
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> decomposition(design);
            decomposition.setThreshold(1.0e-9);
            if(decomposition.rank() < 4) {
                return false;
            }
            center = mean + decomposition.solve(rightHandSide).head<3>();
            return center.allFinite();
        }

        struct SphereSample
        {
            EIGEN_MAKE_ALIGNED_OPERATOR_NEW
            Eigen::Vector3d reportedPoint;
            Eigen::Matrix3d flangeRotation;
        };

        using SphereSamples = std::vector<
            SphereSample, Eigen::aligned_allocator<SphereSample>>;

        double evaluateSphere(
            const SphereSamples& samples,
            const Vector6& state,
            double effectiveRadius,
            Eigen::MatrixXd* jacobian,
            Eigen::VectorXd* residuals)
        {
            if(jacobian) {
                jacobian->resize(samples.size(), 6);
            }
            if(residuals) {
                residuals->resize(samples.size());
            }
            double squaredError = 0.0;
            for(std::size_t index = 0; index < samples.size(); ++index) {
                const auto& sample = samples[index];
                const Eigen::Vector3d radial = sample.reportedPoint +
                    sample.flangeRotation * state.head<3>() - state.tail<3>();
                const double distance = radial.norm();
                if(distance < geometricEpsilon) {
                    return std::numeric_limits<double>::infinity();
                }
                const double residual = distance - effectiveRadius;
                squaredError += residual * residual;
                if(residuals) {
                    (*residuals)(static_cast<Eigen::Index>(index)) = residual;
                }
                if(jacobian) {
                    const Eigen::Vector3d unit = radial / distance;
                    jacobian->block<1, 3>(index, 0) = unit.transpose() * sample.flangeRotation;
                    jacobian->block<1, 3>(index, 3) = -unit.transpose();
                }
            }
            return squaredError;
        }

        bool residualsAccepted(double rms, double maximum, const ProbeFitLimits& limits)
        {
            return std::isfinite(rms) && std::isfinite(maximum) &&
                rms <= limits.maximumRmsResidualMeters && maximum <= limits.maximumResidualMeters;
        }
    }

    PlanningResult<ProbePlan> AutomaticProbeCalibration::makeSpherePlan(
        const SphereProbeParameters& parameters,
        SphereProbePhase phase,
        const Eigen::Isometry3d& initialFlangeFromTool,
        const ProbeMotionParameters& motion,
        std::uint32_t sessionId)
    {
        const double effectiveRadius = parameters.calibrationBallRadiusMeters +
            parameters.probeBallRadiusMeters;
        if(!parameters.predictedCenterBaseMeters.allFinite() ||
            !positive(parameters.calibrationBallRadiusMeters) ||
            !positive(parameters.probeBallRadiusMeters) || !validMotion(motion) ||
            !validArc(parameters.seedAngleRadians, parameters.arcRadians) ||
            !validOrientation(parameters.referenceToolOrientationBase) ||
            parameters.pointsPerLatitude < 3 || parameters.pointsPerLatitude > 49 ||
            !std::isfinite(parameters.safeZBaseMeters) ||
            parameters.safeZBaseMeters <= parameters.predictedCenterBaseMeters.z() +
                effectiveRadius + motion.approachClearanceMeters ||
            motion.searchOvertravelMeters >= effectiveRadius || !rigid(initialFlangeFromTool)) {
            return PlanningResult<ProbePlan>::failure(
                PlanningErrorCode::InvalidArgument,
                "Invalid sphere probing geometry, tool, speeds, arc or safe height.");
        }
        ProbePlan plan = newPlan(initialFlangeFromTool, motion, sessionId);
        const Eigen::Matrix3d reference =
            parameters.referenceToolOrientationBase.normalized().toRotationMatrix();
        auto append = [&](const Eigen::Vector3d& normal) {
            const Eigen::Matrix3d rotation = phase == SphereProbePhase::FixedOrientation
                ? reference : inwardOrientation(normal, reference);
            addTarget(plan, parameters.predictedCenterBaseMeters, effectiveRadius,
                normal, parameters.safeZBaseMeters, rotation, motion);
        };
        append(Eigen::Vector3d::UnitZ());
        for(double latitude : { pi / 6.0, pi / 3.0 }) {
            for(int slot = 0; slot < parameters.pointsPerLatitude; ++slot) {
                const double longitude = parameters.seedAngleRadians - parameters.arcRadians / 2.0 +
                    parameters.arcRadians * slot / (parameters.pointsPerLatitude - 1);
                append(Eigen::Vector3d(std::sin(latitude) * std::cos(longitude),
                    std::sin(latitude) * std::sin(longitude), std::cos(latitude)));
            }
        }
        auto validation = validatePlan(plan);
        if(!validation) {
            return PlanningResult<ProbePlan>::failure(validation.error.code, validation.error.message);
        }
        return PlanningResult<ProbePlan>::success(std::move(plan));
    }

    PlanningResult<ProbePlan> AutomaticProbeCalibration::makeCirclePlan(
        const CircleProbeParameters& parameters,
        const Eigen::Isometry3d& initialFlangeFromTool,
        const ProbeMotionParameters& motion,
        std::uint32_t sessionId)
    {
        const double effectiveRadius = parameters.fixtureRadiusMeters + parameters.probeBallRadiusMeters;
        if(!parameters.predictedCenterBaseMeters.allFinite() ||
            !positive(parameters.fixtureRadiusMeters) || !positive(parameters.probeBallRadiusMeters) ||
            !validMotion(motion) || !validArc(parameters.seedAngleRadians, parameters.arcRadians) ||
            !validOrientation(parameters.referenceToolOrientationBase) || !rigid(initialFlangeFromTool) ||
            !std::isfinite(parameters.safeZBaseMeters) ||
            parameters.safeZBaseMeters <= parameters.predictedCenterBaseMeters.z() ||
            motion.searchOvertravelMeters >= effectiveRadius) {
            return PlanningResult<ProbePlan>::failure(
                PlanningErrorCode::InvalidArgument,
                "Invalid circle probing geometry, tool, speeds, arc or safe height.");
        }
        ProbePlan plan = newPlan(initialFlangeFromTool, motion, sessionId);
        const Eigen::Matrix3d rotation =
            parameters.referenceToolOrientationBase.normalized().toRotationMatrix();
        for(int slot = 0; slot < 6; ++slot) {
            const double angle = parameters.seedAngleRadians - parameters.arcRadians / 2.0 +
                parameters.arcRadians * slot / 5.0;
            addTarget(plan, parameters.predictedCenterBaseMeters, effectiveRadius,
                Eigen::Vector3d(std::cos(angle), std::sin(angle), 0.0),
                parameters.safeZBaseMeters, rotation, motion);
        }
        auto validation = validatePlan(plan);
        if(!validation) {
            return PlanningResult<ProbePlan>::failure(validation.error.code, validation.error.message);
        }
        return PlanningResult<ProbePlan>::success(std::move(plan));
    }

    PlanningResult<void> AutomaticProbeCalibration::validatePlan(const ProbePlan& plan)
    {
        ProbeMotionParameters motion;
        motion.fastSpeedMetersPerSecond = plan.fastSpeedMetersPerSecond;
        motion.touchSpeedMetersPerSecond = plan.touchSpeedMetersPerSecond;
        motion.diSignalName = plan.diSignalName;
        motion.activeLevel = plan.activeLevel;
        if(plan.sessionId < 1 || plan.sessionId > 999999 || plan.targets.empty() ||
            plan.targets.size() > 99 || !rigid(plan.initialFlangeFromTool) || !validMotion(motion)) {
            return PlanningResult<void>::failure(
                PlanningErrorCode::InvalidArgument, "Invalid probe plan session, count, tool or motion parameters.");
        }
        const double safeZ = plan.targets.front().pre.translation().z();
        for(std::size_t index = 0; index < plan.targets.size(); ++index) {
            const auto& target = plan.targets[index];
            const Eigen::Vector3d search = target.end.translation() - target.approach.translation();
            if(target.index != static_cast<int>(index) + 1 || !rigid(target.pre) ||
                !rigid(target.approach) || !rigid(target.end) || search.norm() < 0.0002 ||
                (target.pre.linear() - target.approach.linear()).norm() > 1.0e-8 ||
                (target.end.linear() - target.approach.linear()).norm() > 1.0e-8 ||
                (target.pre.translation().head<2>() - target.approach.translation().head<2>()).norm() > 1.0e-8 ||
                target.pre.translation().z() + 1.0e-9 < target.approach.translation().z() ||
                std::abs(target.pre.translation().z() - safeZ) > 1.0e-8) {
                return PlanningResult<void>::failure(PlanningErrorCode::InvalidArgument,
                    "Probe target must preserve search orientation and retreat vertically to the common safe height.");
            }
        }
        return PlanningResult<void>::success();
    }

    PlanningResult<SphereTcpCalibrationResult> AutomaticProbeCalibration::solveSphereTcp(
        const SphereProbeParameters& parameters,
        const Eigen::Isometry3d& initialFlangeFromTool,
        const ProbeObservationList& fixedOrientationObservations,
        const ProbeObservationList& variedOrientationObservations,
        const ProbeFitLimits& limits)
    {
        using Result = PlanningResult<SphereTcpCalibrationResult>;
        const std::size_t expectedCount = parameters.pointsPerLatitude >= 3 &&
            parameters.pointsPerLatitude <= 49 ? 1 + 2 * parameters.pointsPerLatitude : 0;
        if(!positive(parameters.calibrationBallRadiusMeters) || !positive(parameters.probeBallRadiusMeters) ||
            !rigid(initialFlangeFromTool) || !validLimits(limits) ||
            expectedCount == 0 ||
            !observationsValid(fixedOrientationObservations, expectedCount) ||
            !observationsValid(variedOrientationObservations, expectedCount)) {
            return Result::failure(PlanningErrorCode::InvalidArgument,
                "Sphere TCP calibration needs valid tool data and both complete indexed pose sets.");
        }
        const Eigen::Matrix3d fixedRotation =
            fixedOrientationObservations.front().baseFromReportedTool.linear();
        for(const auto& observation : fixedOrientationObservations) {
            if((observation.baseFromReportedTool.linear() - fixedRotation).norm() > 1.0e-4) {
                return Result::failure(PlanningErrorCode::InvalidArgument,
                    "First sphere measurement phase must keep one fixed tool orientation.");
            }
        }
        Eigen::Vector3d apparentCenter;
        if(!sphereSeed(fixedOrientationObservations, apparentCenter)) {
            return Result::failure(PlanningErrorCode::SingularFit,
                "Fixed-orientation sphere samples do not span a three-dimensional surface.");
        }
        SphereSamples samples;
        auto append = [&](const ProbeObservationList& observations) {
            for(const auto& observation : observations) {
                SphereSample sample;
                sample.reportedPoint = observation.baseFromReportedTool.translation();
                sample.flangeRotation = observation.baseFromReportedTool.linear() *
                    initialFlangeFromTool.linear().transpose();
                samples.push_back(std::move(sample));
            }
        };
        append(fixedOrientationObservations);
        append(variedOrientationObservations);
        Vector6 state = Vector6::Zero();
        state.tail<3>() = apparentCenter;
        const double effectiveRadius = parameters.calibrationBallRadiusMeters + parameters.probeBallRadiusMeters;
        double objective = evaluateSphere(samples, state, effectiveRadius, nullptr, nullptr);
        double damping = 1.0e-5;
        int iterations = 0;
        for(; iterations < 100; ++iterations) {
            Eigen::MatrixXd jacobian;
            Eigen::VectorXd residuals;
            evaluateSphere(samples, state, effectiveRadius, &jacobian, &residuals);
            const Matrix6 normal = jacobian.transpose() * jacobian;
            const Vector6 gradient = jacobian.transpose() * residuals;
            if(gradient.norm() < 1.0e-12) {
                break;
            }
            bool accepted = false;
            Vector6 acceptedStep = Vector6::Zero();
            for(int attempt = 0; attempt < 14; ++attempt) {
                Matrix6 damped = normal;
                for(int index = 0; index < 6; ++index) {
                    damped(index, index) += damping * std::max(1.0, normal(index, index));
                }
                const Vector6 step = damped.ldlt().solve(-gradient);
                if(!step.allFinite()) {
                    damping *= 10.0;
                    continue;
                }
                const Vector6 candidate = state + step;
                const double candidateObjective = evaluateSphere(samples, candidate, effectiveRadius, nullptr, nullptr);
                if(std::isfinite(candidateObjective) && candidateObjective < objective) {
                    state = candidate;
                    objective = candidateObjective;
                    acceptedStep = step;
                    damping = std::max(1.0e-12, damping * 0.25);
                    accepted = true;
                    break;
                }
                damping *= 10.0;
            }
            if(!accepted || acceptedStep.norm() < 1.0e-11) {
                break;
            }
        }
        Eigen::MatrixXd jacobian;
        Eigen::VectorXd residuals;
        objective = evaluateSphere(samples, state, effectiveRadius, &jacobian, &residuals);
        if(!std::isfinite(objective) || !jacobian.allFinite()) {
            return Result::failure(PlanningErrorCode::SingularFit, "Sphere TCP fit did not converge to finite geometry.");
        }
        Eigen::JacobiSVD<Eigen::MatrixXd> decomposition(jacobian);
        const auto singular = decomposition.singularValues();
        int rank = 0;
        for(Eigen::Index index = 0; index < singular.size(); ++index) {
            if(singular(index) > singular(0) * 1.0e-8) {
                ++rank;
            }
        }
        const double condition = rank == 6 ? singular(0) / singular(5)
            : std::numeric_limits<double>::infinity();
        if(rank < 6 || condition > limits.maximumConditionNumber) {
            return Result::failure(PlanningErrorCode::SingularFit,
                "Sphere TCP pose diversity is insufficient: the joint center/TCP fit is unobservable or ill-conditioned.");
        }
        SphereTcpCalibrationResult result;
        result.flangeFromTool = initialFlangeFromTool;
        result.tcpCorrectionFlangeMeters = state.head<3>();
        result.flangeFromTool.translation() += result.tcpCorrectionFlangeMeters;
        result.sphereCenterBaseMeters = state.tail<3>();
        result.rmsResidualMeters = std::sqrt(objective / static_cast<double>(samples.size()));
        result.maximumResidualMeters = residuals.cwiseAbs().maxCoeff();
        result.conditionNumber = condition;
        result.rank = rank;
        result.iterations = iterations;
        if(result.tcpCorrectionFlangeMeters.norm() > limits.maximumTcpCorrectionMeters ||
            !residualsAccepted(result.rmsResidualMeters, result.maximumResidualMeters, limits)) {
            return Result::failure(PlanningErrorCode::AlignmentFailed,
                "Sphere TCP correction or measured residual exceeds the calibration acceptance limits.");
        }
        return Result::success(std::move(result));
    }

    PlanningResult<CircleProbeCalibrationResult> AutomaticProbeCalibration::solveCircle(
        const CalibrationPointList& measuredProbeCentersBaseMeters,
        double probeBallRadiusMeters,
        const ProbeFitLimits& limits)
    {
        using Result = PlanningResult<CircleProbeCalibrationResult>;
        if(!positive(probeBallRadiusMeters) || !validLimits(limits)) {
            return Result::failure(PlanningErrorCode::InvalidArgument,
                "Invalid probe ball radius or circle fit acceptance limits.");
        }
        auto centerFit = WorkpieceCalibrationSolver::fitCircle2d(
            measuredProbeCentersBaseMeters, limits.axialPlaneToleranceMeters);
        if(!centerFit) {
            return Result::failure(centerFit.error.code, centerFit.error.message);
        }
        Eigen::Vector3d center = centerFit.value.axisPointBaseMeters;
        double radius = centerFit.value.radiusMeters;
        for(int iteration = 0; iteration < 30; ++iteration) {
            Eigen::Matrix<double, 6, 3> jacobian;
            Eigen::Matrix<double, 6, 1> residuals;
            for(int index = 0; index < 6; ++index) {
                const Eigen::Vector2d radial =
                    (measuredProbeCentersBaseMeters[index] - center).head<2>();
                const double distance = radial.norm();
                if(distance < geometricEpsilon) {
                    return Result::failure(PlanningErrorCode::SingularFit, "Circle sample coincides with fitted center.");
                }
                jacobian.row(index) << -radial.x() / distance, -radial.y() / distance, -1.0;
                residuals(index) = distance - radius;
            }
            const Eigen::Vector3d step = jacobian.colPivHouseholderQr().solve(-residuals);
            if(!step.allFinite()) {
                return Result::failure(PlanningErrorCode::SingularFit, "Circle geometric fit is singular.");
            }
            center.x() += step.x();
            center.y() += step.y();
            radius += step.z();
            if(step.norm() < 1.0e-11) {
                break;
            }
        }
        if(!std::isfinite(radius) || radius <= probeBallRadiusMeters) {
            return Result::failure(PlanningErrorCode::InvalidArgument,
                "Measured external circle radius must exceed the probe ball radius.");
        }
        Eigen::Matrix<double, 6, 3> jacobian;
        double squaredResidual = 0.0;
        double maximumResidual = 0.0;
        std::vector<double> residuals;
        for(int index = 0; index < 6; ++index) {
            const Eigen::Vector2d radial = (measuredProbeCentersBaseMeters[index] - center).head<2>();
            const double distance = radial.norm();
            if(distance < geometricEpsilon) {
                return Result::failure(PlanningErrorCode::SingularFit, "Circle radial direction is undefined.");
            }
            jacobian.row(index) << -radial.x() / distance, -radial.y() / distance, -1.0;
            const double residual = distance - radius;
            residuals.push_back(residual);
            squaredResidual += residual * residual;
            maximumResidual = std::max(maximumResidual, std::abs(residual));
        }
        Eigen::JacobiSVD<Eigen::Matrix<double, 6, 3>> decomposition(jacobian);
        const auto singular = decomposition.singularValues();
        const double condition = singular(2) > singular(0) * 1.0e-9
            ? singular(0) / singular(2) : std::numeric_limits<double>::infinity();
        const double rms = std::sqrt(squaredResidual / 6.0);
        if(condition > limits.maximumConditionNumber || !residualsAccepted(rms, maximumResidual, limits)) {
            return Result::failure(PlanningErrorCode::SingularFit,
                "Measured circle residual or conditioning exceeds the calibration acceptance limits.");
        }
        CircleProbeCalibrationResult result;
        result.probeCenterFit = std::move(centerFit.value);
        result.probeCenterFit.axisPointBaseMeters = center;
        result.probeCenterFit.radiusMeters = radius;
        result.probeCenterFit.rmsResidualMeters = rms;
        result.probeCenterFit.maximumResidualMeters = maximumResidual;
        result.probeCenterFit.residualsMeters = std::move(residuals);
        // Compensate in the measured radial direction, keeping each contact's
        // measured radius and Z. Never replace noisy contacts by an ideal circle.
        for(const auto& point : measuredProbeCentersBaseMeters) {
            Eigen::Vector3d direction = point - center;
            direction.z() = 0.0;
            direction.normalize();
            result.compensatedSurfacePointsBaseMeters.push_back(
                point - probeBallRadiusMeters * direction);
        }
        auto fixtureFit = WorkpieceCalibrationSolver::fitCircle2d(
            result.compensatedSurfacePointsBaseMeters, limits.axialPlaneToleranceMeters);
        if(!fixtureFit) {
            return Result::failure(fixtureFit.error.code, fixtureFit.error.message);
        }
        result.fixtureFit = std::move(fixtureFit.value);
        return Result::success(std::move(result));
    }
}
