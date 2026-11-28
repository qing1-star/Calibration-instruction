#include <CalibrationInstructionTranslation/ABBTranslation/RapidModuleGenerator.h>

#include <RotationBodyTrajectoryPlanning/TrajectoryPlanning/TrajectoryGroupEditor.h>
#include <RotationBodyTrajectoryPlanning/TrajectoryPlanning/TrajectoryPlanner.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <locale>
#include <optional>
#include <sstream>

namespace smrobot::spray::rotationbody
{
    namespace
    {
        constexpr const char* undefinedExternalAxes = "[9E9,9E9,9E9,9E9,9E9,9E9]";

        std::string number(double value)
        {
            if(std::abs(value) < 5.0e-10) {
                value = 0.0;
            }
            std::ostringstream stream;
            stream.imbue(std::locale::classic());
            stream << std::fixed << std::setprecision(6) << value;
            std::string result = stream.str();
            while(result.size() > 1 && result.back() == '0') {
                result.pop_back();
            }
            if(!result.empty() && result.back() == '.') {
                result.pop_back();
            }
            return result;
        }

        std::string padded2(int value)
        {
            std::ostringstream stream;
            stream << std::setw(2) << std::setfill('0') << value;
            return stream.str();
        }

        std::string padded3(int value)
        {
            std::ostringstream stream;
            stream << std::setw(3) << std::setfill('0') << value;
            return stream.str();
        }

        Eigen::Isometry3d basePose(
            const PublishedTrajectoryPlan& plan,
            const TrajectoryPosePoint& point)
        {
            return plan.baseFromPlanning * point.planningFromTool;
        }

        std::string robtarget(
            const std::string& name,
            const Eigen::Isometry3d& pose)
        {
            Eigen::Quaterniond quaternion(pose.linear());
            quaternion.normalize();
            if(quaternion.w() < 0.0) {
                quaternion.coeffs() *= -1.0;
            }
            const Eigen::Vector3d millimeters = pose.translation() * 1000.0;
            std::ostringstream stream;
            stream << "    VAR robtarget " << name << ":=[["
                << number(millimeters.x()) << ','
                << number(millimeters.y()) << ','
                << number(millimeters.z()) << "],["
                << number(quaternion.w()) << ','
                << number(quaternion.x()) << ','
                << number(quaternion.y()) << ','
                << number(quaternion.z())
                << "],[0,0,0,0]," << undefinedExternalAxes << "];\n";
            return stream.str();
        }

        std::string readCurrentTarget(const RapidExportSettings& settings)
        {
            return "        currentPosition:=CRobT(\\Tool:=" + settings.toolDataName +
                "\\WObj:=wobj0);\n";
        }

        void assignExternalAxes(
            std::ostream& output,
            const std::string& target,
            const char* axes)
        {
            output << "        " << target << ".extax:=" << axes << ";\n";
        }

        const TrajectoryPass* sequencePass(
            const PublishedTrajectoryPlan& plan,
            const RapidSequenceEntry& entry)
        {
            return entry.kind == RapidSequenceEntryKind::Trajectory
                ? TrajectoryGroupEditor::find(plan.group, entry.trajectoryPassId)
                : nullptr;
        }

        Eigen::Matrix3d orientationWithoutTilt(
            const PublishedTrajectoryPlan& plan,
            const TrajectoryPosePoint& point)
        {
            return TrajectoryPlanner::levelSprayAxisAroundLocalY(
                basePose(plan, point).linear());
        }

        PlanningResult<Eigen::Matrix3d> safetyOrientation(
            const PublishedTrajectoryPlan& plan,
            const std::vector<RapidSequenceEntry>& sequence,
            std::size_t safetyIndex)
        {
            if(plan.group.autoSafetyTransitions) {
                const auto* anchor = TrajectoryGroupEditor::find(plan.group,
                    sequence[safetyIndex].trajectoryPassId);
                if(anchor != nullptr && anchor->trajectory.hasValidPoints()) {
                    return PlanningResult<Eigen::Matrix3d>::success(
                        (plan.baseFromPlanning * TrajectoryGroupEditor::safetyPosePlanning(
                            plan.group, anchor->trajectory.linearPoints.front().planningFromTool,
                            anchor->trajectory.parameters.tiltRadians)).linear());
                }
            }
            for(std::size_t index = safetyIndex + 1; index < sequence.size(); ++index) {
                if(const TrajectoryPass* pass = sequencePass(plan, sequence[index])) {
                    return PlanningResult<Eigen::Matrix3d>::success(
                        orientationWithoutTilt(
                            plan, pass->trajectory.linearPoints.front()));
                }
            }
            for(std::size_t index = safetyIndex; index-- > 0;) {
                if(const TrajectoryPass* pass = sequencePass(plan, sequence[index])) {
                    return PlanningResult<Eigen::Matrix3d>::success(
                        orientationWithoutTilt(
                            plan, pass->trajectory.linearPoints.back()));
                }
            }
            return PlanningResult<Eigen::Matrix3d>::failure(
                PlanningErrorCode::InvalidArgument,
                "A safety point requires an adjacent trajectory from which to remove tilt.");
        }

        bool coincident(
            const Eigen::Vector3d& lhs,
            const Eigen::Vector3d& rhs) noexcept
        {
            return (lhs - rhs).norm() <= 1.0e-7;
        }
    }

    PlanningResult<RapidModule> RapidModuleGenerator::generate(
        const PublishedTrajectoryPlan& inputPlan,
        const RapidExportSettings& inputSettings,
        const std::vector<RapidSequenceEntry>& inputSequence)
    {
        PublishedTrajectoryPlan plan = inputPlan;
        RapidExportSettings settings = inputSettings;
        std::vector<RapidSequenceEntry> sequence = inputSequence;
        if(plan.group.autoSafetyTransitions) {
            const auto refreshed = TrajectoryGroupEditor::refreshSchedule(plan.group);
            if(!refreshed) return PlanningResult<RapidModule>::failure(
                refreshed.error.code, refreshed.error.message);
            settings.safetyPositionBaseMeters = plan.baseFromPlanning *
                plan.group.safetyPositionPlanningMeters;
            settings.safetySpeedMetersPerSecond = plan.group.safetySpeedMetersPerSecond;
            sequence = TrajectoryGroupEditor::automaticExecutionSequence(plan.group);
        }
        if(plan.objectId.empty() || !plan.baseFromPlanning.matrix().allFinite() ||
            !settings.safetyPositionBaseMeters.allFinite() ||
            !std::isfinite(settings.safetySpeedMetersPerSecond) ||
            settings.safetySpeedMetersPerSecond <= 0.0 ||
            !isValidRapidIdentifier(settings.moduleName) ||
            !isValidRapidIdentifier(settings.toolDataName) || sequence.empty()) {
            return PlanningResult<RapidModule>::failure(
                PlanningErrorCode::InvalidArgument,
                "ABB RAPID settings, workpiece base pose, or instruction sequence is invalid.");
        }
        PlanningResult<void> groupValidation = TrajectoryGroupEditor::validate(plan.group);
        if(!groupValidation) {
            return PlanningResult<RapidModule>::failure(
                groupValidation.error.code,
                groupValidation.error.message);
        }

        std::ostringstream declarations;
        std::ostringstream externalAxisAssignments;
        std::ostringstream procedure;
        declarations.imbue(std::locale::classic());
        procedure.imbue(std::locale::classic());
        RapidPreviewSteps previewSteps;
        declarations << "    VAR speeddata vSafeCustom:=["
            << number(settings.safetySpeedMetersPerSecond * 1000.0)
            << ",100,5000,1000];\n";
        if(plan.group.autoSafetyTransitions && plan.group.cycleCount > 1) {
            const auto singleCycle = sequence;
            for(std::size_t cycle = 1; cycle < plan.group.cycleCount; ++cycle) {
                sequence.insert(sequence.end(), singleCycle.begin(), singleCycle.end());
            }
        }
        int safetyNumber = 0;
        int trajectoryNumber = 0;
        std::optional<Eigen::Isometry3d> previousTrajectoryEnd;
        for(std::size_t sequenceIndex = 0;
            sequenceIndex < sequence.size(); ++sequenceIndex) {
            const RapidSequenceEntry& entry = sequence[sequenceIndex];
            if(entry.kind == RapidSequenceEntryKind::SafetyPoint) {
                const PlanningResult<Eigen::Matrix3d> orientation =
                    safetyOrientation(plan, sequence, sequenceIndex);
                if(!orientation) {
                    return PlanningResult<RapidModule>::failure(
                        orientation.error.code,
                        orientation.error.message);
                }
                ++safetyNumber;
                const std::string name = "pSafe" + padded3(safetyNumber);
                Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                pose.translation() = settings.safetyPositionBaseMeters;
                pose.linear() = orientation.value;
                declarations << robtarget(name, pose);
                assignExternalAxes(externalAxisAssignments, name, "currentPosition.extax");
                procedure << "        MoveJ " << name
                    << ",vSafeCustom,fine," << settings.toolDataName
                    << "\\WObj:=wobj0;\n";
                RapidPreviewStep preview;
                preview.sourceKind = RapidSequenceEntryKind::SafetyPoint;
                preview.instruction = "MoveJ";
                preview.targetName = name;
                preview.sequenceIndex = sequenceIndex;
                preview.baseFromTool = pose;
                previewSteps.push_back(std::move(preview));
                previousTrajectoryEnd.reset();
                continue;
            }

            const TrajectoryPass* pass = sequencePass(plan, entry);
            if(pass == nullptr || !pass->trajectory.hasValidPoints()) {
                return PlanningResult<RapidModule>::failure(
                    PlanningErrorCode::InvalidArgument,
                    "The ABB instruction sequence references a missing trajectory.");
            }
            ++trajectoryNumber;
            const std::string suffix = padded3(trajectoryNumber);
            const std::string startName = "pTraj" + suffix + "Start";
            const std::string endName = "pTraj" + suffix + "End";
            const std::string speedName = "vSpray" + suffix;
            Eigen::Isometry3d start =
                basePose(plan, pass->trajectory.linearPoints.front());
            Eigen::Isometry3d end =
                basePose(plan, pass->trajectory.linearPoints.back());
            if(previousTrajectoryEnd && coincident(
                previousTrajectoryEnd->translation(), start.translation())) {
                start.linear() = previousTrajectoryEnd->linear();
                end.linear() = previousTrajectoryEnd->linear();
            }
            declarations << "    VAR speeddata " << speedName << ":=["
                << number(pass->trajectory.parameters.speedMetersPerSecond * 1000.0)
                << ",100,5000,1000];\n";
            declarations
                << robtarget(startName, start)
                << robtarget(endName, end);
            assignExternalAxes(externalAxisAssignments, startName, "currentPosition.extax");
            assignExternalAxes(externalAxisAssignments, endName, "currentPosition.extax");
            procedure << "        MoveJ " << startName
                << ",vSafeCustom,fine," << settings.toolDataName
                << "\\WObj:=wobj0;\n"
                << "        MoveL " << endName << ',' << speedName
                << ",fine," << settings.toolDataName
                << "\\WObj:=wobj0;\n";

            RapidPreviewStep startPreview;
            startPreview.sourceKind = RapidSequenceEntryKind::Trajectory;
            startPreview.instruction = "MoveJ";
            startPreview.targetName = startName;
            startPreview.trajectoryPassId = entry.trajectoryPassId;
            startPreview.sequenceIndex = sequenceIndex;
            startPreview.baseFromTool = start;
            previewSteps.push_back(std::move(startPreview));
            RapidPreviewStep endPreview;
            endPreview.sourceKind = RapidSequenceEntryKind::Trajectory;
            endPreview.instruction = "MoveL";
            endPreview.targetName = endName;
            endPreview.trajectoryPassId = entry.trajectoryPassId;
            endPreview.sequenceIndex = sequenceIndex;
            endPreview.baseFromTool = end;
            previewSteps.push_back(std::move(endPreview));
            previousTrajectoryEnd = end;
        }
        RapidModule module;
        std::ostringstream output;
        output << "MODULE " << settings.moduleName << "\n"
            << "    ! Generated by RS2026 rotation-body trajectory planning.\n"
            << "    ! Workpiece-local poses are converted with T_base_planning.\n"
            << "    ! Hold active external axes at the positions read at program start.\n"
            << "    ! Verify reachability, collisions, TCP and robot configuration in RobotStudio.\n\n"
            << declarations.str() << '\n'
            << "    PROC main()\n"
            << "        VAR robtarget currentPosition;\n"
            << "        ConfJ \\Off;\n"
            << "        ConfL \\Off;\n"
            << "        WaitTime \\InPos,0;\n"
            << readCurrentTarget(settings)
            << externalAxisAssignments.str() << '\n'
            << procedure.str()
            << "    ENDPROC\n"
            << "ENDMODULE\n";
        module.code = output.str();
        module.previewSteps = std::move(previewSteps);
        return PlanningResult<RapidModule>::success(std::move(module));
    }

    PlanningResult<RapidModule> RapidModuleGenerator::generateScheme(
        const PublishedTrajectoryPlan& inputPlan,
        const RapidExportSettings& inputSettings,
        const std::vector<RapidSequenceEntry>& inputSequence)
    {
        PublishedTrajectoryPlan plan = inputPlan;
        RapidExportSettings settings = inputSettings;
        std::vector<RapidSequenceEntry> sequence = inputSequence;
        if(plan.group.autoSafetyTransitions) {
            const auto refreshed = TrajectoryGroupEditor::refreshSchedule(plan.group);
            if(!refreshed) return PlanningResult<RapidModule>::failure(
                refreshed.error.code, refreshed.error.message);
            settings.safetyPositionBaseMeters = plan.baseFromPlanning *
                plan.group.safetyPositionPlanningMeters;
            settings.safetySpeedMetersPerSecond = plan.group.safetySpeedMetersPerSecond;
            sequence = TrajectoryGroupEditor::automaticExecutionSequence(plan.group);
        }
        if(plan.objectId.empty() || !plan.baseFromPlanning.matrix().allFinite() ||
            !settings.safetyPositionBaseMeters.allFinite() ||
            !std::isfinite(settings.safetySpeedMetersPerSecond) ||
            settings.safetySpeedMetersPerSecond <= 0.0 ||
            !isValidRapidIdentifier(settings.moduleName) ||
            !isValidRapidIdentifier(settings.toolDataName) || sequence.empty()) {
            return PlanningResult<RapidModule>::failure(
                PlanningErrorCode::InvalidArgument,
                "ABB RAPID settings, workpiece base pose, or instruction sequence is invalid.");
        }
        PlanningResult<void> groupValidation = TrajectoryGroupEditor::validate(plan.group);
        if(!groupValidation) {
            return PlanningResult<RapidModule>::failure(
                groupValidation.error.code,
                groupValidation.error.message);
        }

        struct IndexedPass
        {
            const TrajectoryPass* pass{ nullptr };
        };
        std::vector<IndexedPass> passes;
        for(std::size_t index = 0; index < sequence.size(); ++index) {
            if(sequence[index].kind != RapidSequenceEntryKind::Trajectory) continue;
            const TrajectoryPass* pass = sequencePass(plan, sequence[index]);
            if(pass == nullptr || !pass->trajectory.hasValidPoints()) {
                return PlanningResult<RapidModule>::failure(
                    PlanningErrorCode::InvalidArgument,
                    "The ABB instruction sequence references a missing trajectory.");
            }
            passes.push_back({ pass });
        }
        if(passes.size() < 2 || passes.size() % 2 != 0) {
            return PlanningResult<RapidModule>::failure(
                PlanningErrorCode::InvalidArgument,
                "SprayScheme requires an even number of trajectories arranged as forward/return pairs.");
        }
        const double positionerRpm =
            passes.front().pass->trajectory.parameters.positionerRpm;
        if(!std::isfinite(positionerRpm)) {
            return PlanningResult<RapidModule>::failure(
                PlanningErrorCode::InvalidArgument,
                "SprayScheme requires a finite positioner RPM.");
        }

        std::ostringstream speedDeclarations;
        std::ostringstream controlDeclarations;
        std::ostringstream targetDeclarations;
        std::ostringstream externalAxisAssignments;
        std::ostringstream sprayProcedure;
        speedDeclarations.imbue(std::locale::classic());
        controlDeclarations.imbue(std::locale::classic());
        targetDeclarations.imbue(std::locale::classic());
        sprayProcedure.imbue(std::locale::classic());
        speedDeclarations << "    VAR speeddata vSafeCustom:=["
            << number(settings.safetySpeedMetersPerSecond * 1000.0)
            << ",100,5000,1000];\n";
        controlDeclarations << "    PERS num nTableRPM:="
            << number(positionerRpm) << ";\n"
            << "    PERS num nSprayTimes:="
            << (plan.group.autoSafetyTransitions ? plan.group.cycleCount : 15) << ";\n"
            << "    VAR num i;\n"
            << "    VAR num nOperatorOK;\n";

        std::ostringstream firstSprayProcedure;
        firstSprayProcedure.imbue(std::locale::classic());
        for(std::size_t pairIndex = 0; pairIndex < passes.size() / 2; ++pairIndex) {
            const IndexedPass& forward = passes[pairIndex * 2];
            const IndexedPass& returning = passes[pairIndex * 2 + 1];
            if(!std::isfinite(forward.pass->trajectory.parameters.positionerRpm) ||
                !std::isfinite(returning.pass->trajectory.parameters.positionerRpm) ||
                std::abs(forward.pass->trajectory.parameters.positionerRpm - positionerRpm) > 1.0e-9 ||
                std::abs(returning.pass->trajectory.parameters.positionerRpm - positionerRpm) > 1.0e-9) {
                return PlanningResult<RapidModule>::failure(
                    PlanningErrorCode::InvalidArgument,
                    "All trajectories in one SprayScheme export must use the same positioner RPM.");
            }
            if(std::abs(forward.pass->trajectory.parameters.speedMetersPerSecond -
                returning.pass->trajectory.parameters.speedMetersPerSecond) > 1.0e-9) {
                return PlanningResult<RapidModule>::failure(
                    PlanningErrorCode::InvalidArgument,
                    "Each SprayScheme forward/return pair must use the same spray speed.");
            }

            Eigen::Isometry3d start = basePose(
                plan, forward.pass->trajectory.linearPoints.front());
            Eigen::Isometry3d end = basePose(
                plan, forward.pass->trajectory.linearPoints.back());
            Eigen::Isometry3d returnStart = basePose(
                plan, returning.pass->trajectory.linearPoints.front());
            Eigen::Isometry3d returnEnd = basePose(
                plan, returning.pass->trajectory.linearPoints.back());
            if(!coincident(end.translation(), returnStart.translation()) ||
                !coincident(start.translation(), returnEnd.translation())) {
                return PlanningResult<RapidModule>::failure(
                    PlanningErrorCode::InvalidArgument,
                    "Each SprayScheme trajectory pair must return over the same line in reverse.");
            }
            returnEnd.linear() = end.linear();

            if(plan.group.autoSafetyTransitions && !TrajectoryGroupEditor::isContinuousReturn(
                forward.pass->trajectory, returning.pass->trajectory)) {
                return PlanningResult<RapidModule>::failure(PlanningErrorCode::InvalidArgument,
                    "Automatic SprayScheme pairs must form a continuous return without a pose change.");
            }
            const Eigen::Matrix3d pairSafetyOrientation = plan.group.autoSafetyTransitions
                ? (plan.baseFromPlanning * TrajectoryGroupEditor::safetyPosePlanning(plan.group,
                    forward.pass->trajectory.linearPoints.front().planningFromTool,
                    forward.pass->trajectory.parameters.tiltRadians)).linear()
                : orientationWithoutTilt(plan, forward.pass->trajectory.linearPoints.front());

            Eigen::Isometry3d safeIn = Eigen::Isometry3d::Identity();
            safeIn.translation() = settings.safetyPositionBaseMeters;
            safeIn.linear() = pairSafetyOrientation;
            Eigen::Isometry3d safeOut = Eigen::Isometry3d::Identity();
            safeOut.translation() = settings.safetyPositionBaseMeters;
            safeOut.linear() = pairSafetyOrientation;

            const std::string suffix = padded2(static_cast<int>(pairIndex + 1));
            const std::string safeInName = "pSafe" + suffix + "In";
            const std::string startName = "pPass" + suffix + "Start";
            const std::string endName = "pPass" + suffix + "End";
            const std::string returnName = "pPass" + suffix + "Return";
            const std::string safeOutName = "pSafe" + suffix + "Out";
            const std::string speedName = "vSpray" + suffix;
            speedDeclarations << "    VAR speeddata " << speedName << ":=["
                << number(forward.pass->trajectory.parameters.speedMetersPerSecond * 1000.0)
                << ",100,5000,1000];\n";
            targetDeclarations << robtarget(safeInName, safeIn)
                << robtarget(startName, start)
                << robtarget(endName, end)
                << robtarget(returnName, returnEnd)
                << robtarget(safeOutName, safeOut)
                << '\n';
            for(const auto& target : { safeInName, startName, endName, returnName, safeOutName }) {
                assignExternalAxes(externalAxisAssignments, target, "sprayAxes");
            }

            std::ostringstream pairBody;
            pairBody << "        MoveL " << endName << ',' << speedName
                << ",fine," << settings.toolDataName << ";\n"
                << "        MoveL " << returnName << ',' << speedName
                << ",fine," << settings.toolDataName << ";\n"
                << "        MoveJ " << safeOutName
                << ",vSafeCustom,fine," << settings.toolDataName << ";\n\n";
            if(pairIndex > 0 || plan.group.autoSafetyTransitions) {
                sprayProcedure << "        MoveJ " << safeInName
                    << ",vSafeCustom,fine," << settings.toolDataName << ";\n";
            }
            if(pairIndex > 0) {
                firstSprayProcedure << "        MoveJ " << safeInName
                    << ",vSafeCustom,fine," << settings.toolDataName << ";\n";
            }
            sprayProcedure << "        MoveJ " << startName
                << ",vSafeCustom,fine," << settings.toolDataName << ";\n"
                << pairBody.str();
            firstSprayProcedure << "        MoveJ " << startName
                << ",vSafeCustom,fine," << settings.toolDataName << ";\n"
                << pairBody.str();
        }

        std::ostringstream mainProcedure;
        mainProcedure << "    PROC main()\n"
            << "        VAR robtarget currentPosition;\n"
            << "        VAR extjoint sprayAxes;\n"
            << "        ConfJ \\Off;\n"
            << "        ConfL \\Off;\n\n"
            << "        WaitTime \\InPos,0;\n"
            << "        IF nSprayTimes <= 0 THEN\n"
            << "            RETURN;\n"
            << "        ENDIF\n"
            << "        IF NOT IsMechUnitActive(STN1) THEN\n"
            << "            ActUnit STN1;\n"
            << "        ENDIF\n"
            << readCurrentTarget(settings)
            << "        IF currentPosition.extax.eax_a = 9E9 OR currentPosition.extax.eax_b = 9E9 THEN\n"
            << "            TPWrite \"STN1 axes A/B are unavailable.\";\n"
            << "            RETURN;\n"
            << "        ENDIF\n\n"
            << "        ! A must be numeric in independent mode. RobotWare ignores its value.\n"
            << "        sprayAxes:=[0,currentPosition.extax.eax_b,9E9,9E9,9E9,9E9];\n"
            << externalAxisAssignments.str() << '\n'
            << "        StartTable;\n"
            << "        MoveJ pSafe01In,vSafeCustom,fine,"
            << settings.toolDataName << ";\n"
            << "        SprayFirst;\n"
            << "        FOR i FROM 2 TO nSprayTimes DO\n"
            << "            SprayOnce;\n"
            << "        ENDFOR\n"
            << "        StopTable;\n"
            << "    ENDPROC\n\n"
            << "    PROC StartTable()\n"
            << "        ! Rebase whole revolutions without moving the turntable.\n"
            << "        IndReset STN1,1\\RefNum:=0\\Short;\n"
            << "        WaitTime 0.12;\n"
            << "        IndCMove STN1,1,nTableRPM * 6;\n"
            << "        WaitTime 3;\n"
            << "        ! STN1 keeps rotating while the operator confirms on the teach pendant.\n"
            << "        TPReadFK nOperatorOK,\"STN1 pre-rotation complete. Press OK to start robot.\",\"OK\",\"\",\"\",\"\",\"\";\n"
            << "    ENDPROC\n\n"
            << "    PROC SprayFirst()\n\n"
            << firstSprayProcedure.str()
            << "    ENDPROC\n\n"
            << "    PROC SprayOnce()\n\n"
            << sprayProcedure.str()
            << "    ENDPROC\n\n"
            << "    PROC StopTable()\n"
            << "        IndCMove STN1,1,0;\n"
            << "        WaitTime 0.2;\n"
            << "        WaitUntil IndSpeed(STN1,1\\ZeroSpeed);\n"
            << "        WaitTime 0.2;\n"
            << "        IndReset STN1,1\\RefNum:=0\\Short;\n"
            << "    ENDPROC\n";

        RapidModule module;
        std::ostringstream output;
        output << "MODULE SprayScheme\n"
            << "    ! Generated by RS2026 rotation-body trajectory planning.\n"
            << "    ! Workpiece-local poses are converted with T_base_planning.\n"
            << "    ! nTableRPM is copied from trajectory planning and remains operator-editable.\n"
            << (plan.group.autoSafetyTransitions
                ? "    ! nSprayTimes is copied from the planned group cycle count.\n"
                : "    ! nSprayTimes defaults to 15 and remains operator-editable.\n")
            << "    ! Verify reachability, collisions, TCP and robot configuration in RobotStudio.\n\n"
            << speedDeclarations.str() << '\n'
            << controlDeclarations.str() << '\n'
            << targetDeclarations.str() << '\n'
            << mainProcedure.str()
            << "ENDMODULE\n";
        module.code = output.str();
        return PlanningResult<RapidModule>::success(std::move(module));
    }

    bool RapidModuleGenerator::isValidRapidIdentifier(const std::string& value) noexcept
    {
        if(value.empty() || value.size() > 32 ||
            !std::isalpha(static_cast<unsigned char>(value.front()))) {
            return false;
        }
        return std::all_of(
            value.begin() + 1,
            value.end(),
            [](char character) {
                const unsigned char value = static_cast<unsigned char>(character);
                return std::isalnum(value) || character == '_';
            });
    }
}
