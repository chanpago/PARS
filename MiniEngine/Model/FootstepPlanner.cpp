#include "FootstepPlanner.h"

#include "FramePerformance.h"
#include <cmath>
#include <limits>

using namespace physx;
using namespace PARS;

namespace
{
    constexpr float MinimumStepDistance = 1e-5f;

    void AssignTarget(FootstepCommand& command, const FootstepTarget& target)
    {
        command.target = target;
        // 영역 도형은 이번 틱의 후보에만 보관한다. 경로 검사에서 명령을 복사할 때 힙 할당을 반복하지 않는다.
        command.target.recovery.reachable = {};
        command.target.recovery.capture.clear();
        command.target.recovery.intersections = {};
    }

    float SmoothStep(float t)
    {
        return t * t * (3.0f - 2.0f * t);
    }

    float LiftHeight(const FootstepMotion& motion, float elapsed)
    {
        const float t = PxClamp(elapsed / (.5f * motion.duration), 0.0f, 1.0f);
        return motion.initialHeight * SmoothStep(t);
    }

    float SwingHeight(const FootstepMotion& motion, float progress)
    {
        // 뒷걸음은 최고점을 늦춰 착지점에 가까워질 때까지 발끝과 바닥 사이의 여유를 유지한다.
        const float heightProgress = progress / (1.0f + (motion.liftTimeRatio - 1.0f) * (1.0f - progress));
        return motion.initialHeight * .5f * (1.0f - std::cos(PxTwoPi * heightProgress));
    }

    float MinimumStanceWidth(float idleWidth, const FootstepSettings& settings)
    {
        return (std::max)(idleWidth * settings.minimumStanceWidthRatio,
            settings.preventCrossing ? settings.crossingOffset : 0.0f);
    }

    PxVec3 PredictSwingOutwardOffset(const FootstepInput& input, const FootstepSettings& settings,
        const FootstepSnapshot& state, size_t side)
    {
        const FootstepFootInput& moving = input.feet[side];
        const FootstepFootInput& support = input.feet[1 - side];
        if (moving.grounded || !support.grounded || !support.hasContactSample || !support.available ||
            !moving.hasSoleRectangle || !support.hasSoleRectangle || state.feet[1 - side].IsInProgress() ||
            state.feet[side].target.recovery.mode != FootstepMode::Normal)
        {
            return PxVec3(0);
        }

        const PxVec3 right(input.supportRight.x, 0, input.supportRight.z);
        const float signedIdleWidth = (moving.stanceOffset - support.stanceOffset).dot(right);
        const PxVec3 nextSeparation = (moving.position - support.position) +
            (moving.soleVelocity - support.soleVelocity) * input.fixedDeltaTime;
        if (!nextSeparation.isFinite() || !std::isfinite(signedIdleWidth) || std::abs(signedIdleWidth) <= 1e-6f ||
            std::abs(right.magnitudeSquared() - 1.0f) > .01f || !std::isfinite(settings.recovery.clearance) ||
            settings.recovery.clearance < 0)
        {
            return PxVec3(0);
        }

        const PxVec3 outward = state.feet[side].target.normalStepOutward;
        const PxVec3 alongBoundary(-outward.z, 0, outward.x);
        const float physicalWidth = FootstepSoleHalfExtent(moving.corners, moving.position, outward) +
            FootstepSoleHalfExtent(support.corners, support.position, outward) + settings.recovery.clearance;
        const float currentWidth = (moving.position - support.position).dot(outward);
        // 좁게 출발한 발은 착지 궤적을 따라 벌리고, 공중 보정은 발바닥 겹침과 추가로 좁아지는 폭만 막는다.
        const float stanceWidth = MinimumStanceWidth(std::abs(signedIdleWidth), settings);
        const float minimumWidth = (std::max)(physicalWidth, (std::min)(stanceWidth, currentWidth));
        const float missingWidth = minimumWidth - nextSeparation.dot(outward);
        if (missingWidth <= 0)
        {
            return PxVec3(0);
        }

        // 앞뒤로 스치기 시작하거나 빠져나오는 구간에서는 겹치는 깊이만큼만 보정한다.
        const float combinedHalfLength = FootstepSoleHalfExtent(moving.corners, moving.position, alongBoundary) +
            FootstepSoleHalfExtent(support.corners, support.position, alongBoundary);
        const float foreOverlap = combinedHalfLength - std::abs(nextSeparation.dot(alongBoundary));
        return outward * PxClamp(foreOverlap, 0.0f, (std::min)(missingWidth, minimumWidth));
    }

    PxVec3 SwingPosition(const FootstepCommand& command, const PxVec3& takeoff, float progress)
    {
        // 스윙 중간에는 부족한 폭을 전부 쓰고 이륙점과 착지점에서는 부드럽게 0으로 줄인다.
        const float arc = (std::min)(1.0f, 8.0f * progress * (1.0f - progress));
        PxVec3 position = takeoff + (command.target.position - takeoff) * SmoothStep(progress) +
            command.motion.swingOutwardOffset * SmoothStep(arc) +
            PxVec3(0, SwingHeight(command.motion, progress), 0);
        // 이륙 때 이미 확보한 높이를 중복으로 더하지 않도록 구동과 예측에 같은 상한을 쓴다.
        const float maximumHeight = (std::max)(command.startPosition.y, command.target.position.y) +
            command.motion.initialHeight;
        position.y = (std::min)(position.y, maximumHeight);
        return position;
    }

    bool ValidSettings(const FootstepSettings& s)
    {
        return std::isfinite(s.startPredictionTime) && s.startPredictionTime > 0 &&
            std::isfinite(s.landingPredictionTime) && s.landingPredictionTime > 0 &&
            std::isfinite(s.stanceScale) && s.stanceScale >= 0 &&
            std::isfinite(s.minimumStanceWidthRatio) && s.minimumStanceWidthRatio >= 0 && s.minimumStanceWidthRatio <= 1 &&
            std::isfinite(s.maximumStepLength) && s.maximumStepLength > 0 &&
            std::isfinite(s.crossingOffset) && s.crossingOffset >= 0 &&
            std::isfinite(s.liftHeightScale) && s.liftHeightScale > 0 &&
            std::isfinite(s.backwardLiftTimeRatio) && s.backwardLiftTimeRatio >= 1.0f &&
            std::isfinite(s.stepDuration) && s.stepDuration > 0 &&
            std::isfinite(s.minimumLiftHeight) && s.minimumLiftHeight > 0 &&
            std::isfinite(s.landingLockProgress) && s.landingLockProgress >= .5f && s.landingLockProgress <= 1 &&
            std::isfinite(s.landingLoweringSpeed) && s.landingLoweringSpeed >= 0 &&
            std::isfinite(s.maximumLandingLowering) && s.maximumLandingLowering >= 0 &&
            std::isfinite(s.supportLoadRatio) && s.supportLoadRatio > 0 && s.supportLoadRatio <= 1 &&
            std::isfinite(s.supportConfirmationTime) && s.supportConfirmationTime > 0 &&
            s.fallHeightRatio > 0 && s.fallHeightRatio < 1 &&
            (!s.landingComClampEnabled ||
                (std::isfinite(s.landingComClampHysteresisDegrees) && s.landingComClampHysteresisDegrees >= 0 &&
                    s.landingComClampHysteresisDegrees < 90));
    }

    float HorizontalDistance(const PxVec3& a, const PxVec3& b)
    {
        const PxVec3 delta = a - b;
        return std::sqrt(delta.x * delta.x + delta.z * delta.z);
    }

    float LandingLoweringLimit(const FootstepFootInput& foot, const PxVec3& target, float configuredLimit)
    {
        const FootstepReachInput& reach = foot.reach;
        float depth = foot.calfLength;
        if (reach.legLength > 0 && std::isfinite(reach.legLength) && reach.hip.isFinite() && reach.ankleOffset.isFinite())
        {
            const PxVec3 toAnkle = target + reach.ankleOffset - reach.hip;
            const float verticalSquared = reach.legLength * reach.legLength - toAnkle.x * toAnkle.x - toAnkle.z * toAnkle.z;
            depth = (std::max)(0.0f, toAnkle.y + std::sqrt((std::max)(0.0f, verticalSquared)));
        }
        return configuredLimit > 0 ? (std::min)(depth, configuredLimit) : depth;
    }

    bool HasLoadedContact(const FootstepFootInput& foot)
    {
        return foot.available && foot.hasContactSample && foot.grounded &&
            std::isfinite(foot.normalImpulse) && foot.normalImpulse > 0;
    }

    bool CanBalanceOnFoot(const FootstepFootInput& foot, const FootstepInput& input, const PxVec3& com)
    {
        if (!foot.available || !foot.hasContactSample || !foot.grounded || !foot.hasSoleRectangle ||
            !foot.contactPosition.isFinite() || !foot.position.isFinite() ||
            !IsInsideFootSupportHull(input.hull, com))
        {
            return false;
        }
        if (!foot.reach.sole.empty())
        {
            return IsInsideFootSupportHull(foot.reach.sole, com);
        }
        return IsInsideFootSupportHull(BuildFootSupportHull(FootstepPolygon(foot.corners.begin(), foot.corners.end())), com);
    }

    void ReturnToStance(FootstepCommand& command, const PxVec3& stanceTarget, const FootstepInput& input, const FootstepSettings& settings)
    {
        command.returningToStance = true;
        command.target.position = stanceTarget;
        command.startPosition = command.motion.position;
        command.takeoffPosition = command.startPosition;
        command.trajectoryStartStep = input.completedStep;
        command.initialTarget = command.target.position;
        command.initialDistance = HorizontalDistance(command.startPosition, command.target.position);
        command.target.travelDistance = command.initialDistance;
        command.target.recovery = {};
        const float heightLimit = command.motion.heightLimit;
        command.motion = {};
        command.motion.position = command.takeoffPosition;
        command.motion.duration = PxClamp(settings.stepDuration, MinimumFootstepDuration, MaximumFootstepDuration);
        command.motion.progressPerSecond = 1.0f / command.motion.duration;
        command.motion.heightLimit = heightLimit;
        command.motion.initialHeight = (std::min)(settings.minimumLiftHeight, heightLimit);
        command.motion.landingLockProgress = settings.landingLockProgress;
        command.motion.valid = true;
    }

    void UpdateGroundPlane(const FootstepInput& input, FootstepSnapshot& state)
    {
        PxVec3 position(0);
        PxVec3 normal(0);
        unsigned count = 0;
        for (const FootstepFootInput& foot : input.feet)
        {
            PxVec3 contactNormal = foot.normal;
            if (foot.available && foot.hasContactSample && foot.grounded && (!input.active || HasLoadedContact(foot)) &&
                foot.contactPosition.isFinite() && contactNormal.isFinite() && contactNormal.normalize() > 1e-6f && contactNormal.y >= .70710678f)
            {
                position += foot.contactPosition;
                normal += contactNormal;
                ++count;
            }
        }
        if (count > 0 && normal.normalize() > 1e-6f)
        {
            // 특정 발에 지면 기준 역할을 고정하지 않고 실제 접지 관측을 공유한다.
            state.groundPosition = position / static_cast<float>(count);
            state.groundNormal = normal;
            state.hasGroundPlane = true;
        }
    }

    FootstepComPrediction PredictCom(const FootstepInput& input, const FootstepSettings& settings,
        float predictionTime, float projectionHeight, int movingFoot, FootstepLandingDirection previousDirection)
    {
        FootstepComPrediction result;
        result.origin = PxVec3(input.com.x, projectionHeight, input.com.z);
        result.raw = PxVec3(input.com.x + input.velocity.x * predictionTime,
            projectionHeight, input.com.z + input.velocity.z * predictionTime);
        result.clamped = result.raw;
        result.enabled = settings.landingComClampEnabled;
        result.valid = result.raw.isFinite();
        if (!result.valid || movingFoot < 0 || movingFoot >= static_cast<int>(input.feet.size()))
        {
            return result;
        }
        const size_t supportFoot = static_cast<size_t>(1 - movingFoot);
        const FootstepFootInput& support = input.feet[supportFoot];
        if (!support.available || !support.hasContactSample || !support.grounded || !support.hasSoleRectangle)
        {
            return result;
        }
        // 실제 접지한 반대 발의 사각형으로만 금지 구간을 만들며 고정 각도를 사용하지 않는다.
        PxVec3 forward(-input.supportRight.z, 0, input.supportRight.x);
        if (!forward.isFinite() || forward.normalize() <= 1e-6f)
        {
            result.valid = !result.enabled;
            return result;
        }
        result.region = BuildFootstepLandingRegion(result.origin, support.corners, forward);
        result.region.supportFoot = static_cast<int>(supportFoot);
        if (!result.enabled || !IsInsideFootstepLandingRegion(result.region, result.raw))
        {
            return result;
        }
        const PxVec3 delta = result.raw - result.origin;
        const PxVec3 frontRay = result.region.frontRay;
        const PxVec3 backRay = result.region.backRay;
        const PxVec3 front = frontRay * (std::max)(0.0f, delta.dot(frontRay));
        const PxVec3 back = backRay * (std::max)(0.0f, delta.dot(backRay));
        const float frontError = (delta - front).magnitudeSquared();
        const float backError = (delta - back).magnitudeSquared();
        const float tieTolerance = 1e-6f * delta.magnitudeSquared();
        result.direction = frontError <= backError + tieTolerance ? FootstepLandingDirection::Front : FootstepLandingDirection::Back;
        const float hysteresis = std::tan(settings.landingComClampHysteresisDegrees * PxPi / 180.0f);
        const PxVec3 tangent(-result.region.centerRay.z, 0, result.region.centerRay.x);
        if (previousDirection != FootstepLandingDirection::None &&
            std::abs(delta.dot(tangent)) <= delta.dot(result.region.centerRay) * hysteresis)
        {
            // 발을 바라보는 부채꼴 이등분선 근처에서만 이전 경계 선택을 유지한다.
            result.direction = previousDirection;
        }
        result.clamped = result.origin + (result.direction == FootstepLandingDirection::Front ? front : back);
        result.limited = true;
        result.valid = result.clamped.isFinite();
        return result;
    }

    FootstepTarget MakeTarget(const FootstepInput& input, const FootstepSettings& settings,
        const FootstepSnapshot& state, size_t side)
    {
        FootstepTarget result;
        result.reason = FootstepReason::InvalidTarget;
        const FootstepFootInput& foot = input.feet[side];
        if (!input.hasReference)
        {
            result.reason = FootstepReason::NoReference;
            return result;
        }
        if (!foot.available || !foot.position.isFinite() || !foot.stanceOffset.isFinite())
        {
            return result;
        }
        if (!state.hasGroundPlane)
        {
            result.reason = FootstepReason::NoGroundPlane;
            return result;
        }
        const PxVec3 normal = state.groundNormal;
        PxVec3 origin = state.feet[side].IsInProgress() ? state.feet[side].startPosition : foot.position;
        origin.y -= normal.dot(origin - state.groundPosition) / normal.y;
        const FootstepCommand& command = state.feet[side];
        result.landingCom = PredictCom(input, settings, settings.landingPredictionTime, state.groundPosition.y,
            static_cast<int>(side),
            command.IsInProgress() ? command.landingComDirection : FootstepLandingDirection::None);
        if (!result.landingCom.valid)
        {
            return result;
        }
        result.raw = result.landingCom.clamped;
        result.raw += PxVec3(foot.stanceOffset.x, 0, foot.stanceOffset.z) * settings.stanceScale;
        PxVec3 delta = result.raw - origin;
        delta -= normal * delta.dot(normal);
        const float distance = delta.magnitude();
        if (!result.raw.isFinite() || !std::isfinite(distance))
        {
            return result;
        }
        if (distance > settings.maximumStepLength)
        {
            delta *= settings.maximumStepLength / distance;
            result.lengthLimited = true;
        }
        const FootstepFootInput& other = input.feet[1 - side];
        const float signedIdleWidth = (foot.stanceOffset - other.stanceOffset).dot(input.supportRight);
        const PxVec3 bodyOutward = signedIdleWidth >= 0 ? input.supportRight : -input.supportRight;
        result.normalStepOutward = command.IsInProgress() ? command.target.normalStepOutward :
            GetFootstepNormalOutward(input.velocity, bodyOutward);
        if ((settings.preventCrossing || settings.minimumStanceWidthRatio > 0) &&
            other.available && other.position.isFinite() && other.stanceOffset.isFinite())
        {
            if (!input.supportRight.isFinite() || std::abs(signedIdleWidth) < 1e-6f)
            {
                return result;
            }
            PxVec3 outward = result.normalStepOutward - normal * result.normalStepOutward.dot(normal);
            const float planeScale = outward.normalize();
            if (planeScale < 1e-6f)
            {
                return result;
            }
            // 경사면에서도 반대 발과의 최소 폭은 수평 경계의 법선 방향으로 잰다.
            const float minimumWidth = std::abs(signedIdleWidth) * settings.minimumStanceWidthRatio;
            const float crossingWidth = settings.preventCrossing ? settings.crossingOffset : 0.0f;
            const float relativeOther = (other.position - origin).dot(result.normalStepOutward);
            const float requiredLateral = (relativeOther + (std::max)(minimumWidth, crossingWidth)) / planeScale;
            const float minimumLateral = (std::min)(settings.maximumStepLength, requiredLateral);
            const float lateral = delta.dot(outward);
            if (lateral < minimumLateral)
            {
                PxVec3 tangent = delta - outward * lateral;
                const float limit = std::sqrt((std::max)(0.0f,
                    settings.maximumStepLength * settings.maximumStepLength - minimumLateral * minimumLateral));
                const float tangentLength = tangent.magnitude();
                if (tangentLength > limit && tangentLength > 0)
                {
                    tangent *= limit / tangentLength;
                    result.lengthLimited = true;
                }
                delta = outward * minimumLateral + tangent;
                const float width = lateral * planeScale - relativeOther;
                result.stanceWidthLimited = width < minimumWidth;
                result.crossingLimited = settings.preventCrossing && width < crossingWidth;
                result.lengthLimited = result.lengthLimited || requiredLateral > settings.maximumStepLength;
            }
        }
        result.position = origin + delta;
        result.normal = normal;
        const PxVec3 bodyForward(-input.supportRight.z, 0, input.supportRight.x);
        result.soleForward = command.IsInProgress() && command.motion.landingTargetLocked ?
            command.target.soleForward : GetStandingSoleForward(bodyForward, foot.stanceForwardInComponent);
        result.travelDistance = HorizontalDistance(foot.position, result.position);
        result.separationDistance = other.available && other.position.isFinite() ?
            HorizontalDistance(other.position, result.position) : 0;
        result.valid = result.position.isFinite() && std::isfinite(result.travelDistance);
        result.reason = result.valid ? FootstepReason::ValidTarget : FootstepReason::InvalidTarget;
        return result;
    }

    bool CanReconsiderNormalStep(const FootstepCommand& command, const FootstepFootInput& foot)
    {
        return command.phase == FootstepPhase::AwaitingTakeoff && !command.hasTakenOff &&
            command.target.recovery.mode == FootstepMode::Normal && foot.hasContactSample && foot.grounded;
    }

    float SupportLandingTime(const FootstepInput& input, const FootstepSnapshot& state, size_t side)
    {
        const FootstepFootInput& support = input.feet[1 - side];
        if (!support.available || !support.hasContactSample || !support.grounded || state.feet[1 - side].IsInProgress() ||
            !std::isfinite(support.timeToReachLimit) || support.timeToReachLimit < 0)
        {
            return std::numeric_limits<float>::infinity();
        }
        const FootstepCommand& command = state.feet[side];
        const float elapsed = command.IsInProgress() ?
            static_cast<float>(input.completedStep - command.startedStep) * input.fixedDeltaTime : 0.0f;
        // 이미 발을 드는 데 쓴 시간도 한 걸음의 착지 시한에 포함한다.
        const float budget = (std::max)(0.0f, MaximumFootstepDuration - elapsed);
        const bool running = command.IsInProgress() && !command.justStarted && command.UsesSwingTrajectory();
        const float minimumTime = (std::max)(MinimumFootstepDuration - elapsed, running ? 0.0f : input.fixedDeltaTime);
        return (std::min)(budget, (std::max)(minimumTime, support.timeToReachLimit));
    }

    void UpdateSupportDeadline(FootstepCommand& command, const FootstepInput& input, float remaining)
    {
        FootstepMotion& motion = command.motion;
        const float elapsed = static_cast<float>(input.completedStep - command.trajectoryStartStep) * input.fixedDeltaTime;
        if (command.UsesSwingTrajectory() && elapsed >= motion.duration)
        {
            // 궤적이 끝난 뒤에는 착지 시한을 유지한 채 실제 접촉을 기다린다.
            return;
        }
        if (!motion.hasSupportDeadline && remaining == 0.0f)
        {
            // 첫 유효 예측이 이미 만료됐으면 걸음 시작 기준 시한을 기록한다.
            command.trajectoryStartStep = command.startedStep;
            const float stepElapsed = static_cast<float>(input.completedStep - command.startedStep) * input.fixedDeltaTime;
            motion.duration = (std::min)(stepElapsed, MaximumFootstepDuration);
        }
        else if (!command.UsesSwingTrajectory())
        {
            // 발을 드는 도중 처음 시한이 생기면 직전 구동 위치에서 이어 간다.
            command.takeoffPosition = motion.position;
            command.trajectoryStartStep = input.completedStep;
            motion.duration = remaining;
        }
        else
        {
            const float revisedDuration = elapsed + remaining;
            const float currentProgress = motion.progress + (elapsed - motion.elapsedTime) * motion.progressPerSecond;
            // 하강 중에는 착지를 미루지 않는다. 상승 중에도 한 물리 틱 이상 늦어질 때만 연장한다.
            if (!motion.hasSupportDeadline || revisedDuration < motion.duration ||
                (currentProgress < .5f && revisedDuration - motion.duration >= input.fixedDeltaTime))
            {
                motion.duration = revisedDuration;
            }
        }
        motion.hasSupportDeadline = true;
    }

    bool HasLandingContact(const FootstepCommand& command, const FootstepFootInput& foot,
        const FootstepSettings& settings, bool bearingWeight, bool fallingStep)
    {
        if (!command.hasTakenOff || !HasLoadedContact(foot))
        {
            return false;
        }
        if (fallingStep && (foot.landed || bearingWeight))
        {
            // 넘어지면서 목표보다 일찍 바닥을 짚어도 실제 접촉이 다리를 받치면 그 자리에서 착지한다.
            return true;
        }
        if (!command.motion.hasSupportDeadline || command.motion.progress >= 1)
        {
            return true;
        }
        const FootstepMotion& motion = command.motion;
        const float peakProgress = motion.liftTimeRatio / (1.0f + motion.liftTimeRatio);
        if (bearingWeight && motion.progress > peakProgress &&
            SwingHeight(motion, motion.progress) <= settings.minimumLiftHeight)
        {
            // 하강 끝에 지면이 체중을 받으면 남은 수평 목표로 발을 끌지 않는다.
            return true;
        }
        return foot.hasSoleRectangle && IsInsideFootSupportHull(
            BuildFootSupportHull(FootstepPolygon(foot.corners.begin(), foot.corners.end())), command.target.position);
    }

    FootstepTarget MakeRecoveryTarget(const FootstepInput& input, const FootstepSettings& settings,
        const FootstepSnapshot& state, size_t side, bool needsStep, FootstepTarget normal)
    {
        if (!settings.recovery.enabled || !normal.valid || !input.feet[0].reach.available ||
            !input.feet[1].reach.available || (input.active && !input.feet[1 - side].grounded) || state.groundNormal.y < .995f)
        {
            return normal;
        }
        const FootstepCommand& command = state.feet[side];
        const bool inProgress = command.IsInProgress();
        FootstepRecoveryInput request;
        request.movingFoot = side;
        request.com = input.com;
        request.velocity = input.velocity;
        request.groundHeight = state.groundPosition.y;
        request.forward = PxVec3(-input.supportRight.z, 0, input.supportRight.x).getNormalized();
        request.normalTarget = normal.position;
        request.preferred = normal.landingCom.raw +
            PxVec3(input.feet[side].stanceOffset.x, 0, input.feet[side].stanceOffset.z) * settings.stanceScale;
        if (inProgress)
        {
            request.modeSelection = CanReconsiderNormalStep(command, input.feet[side]) ?
                FootstepRecoveryInput::ModeSelection::GroundedNormal : FootstepRecoveryInput::ModeSelection::KeepCurrent;
        }
        request.stepping = needsStep || inProgress;
        request.tryShorterFirstStep = input.resumingWarmup && !inProgress && input.requestedFoot == static_cast<int>(side);
        request.fallingStep = state.fallStepsRemaining > 0;
        request.locked = inProgress && command.motion.landingTargetLocked;
        request.lockedTarget = command.target.position;
        request.previousMode = inProgress ? command.target.recovery.mode : FootstepMode::Normal;
        request.hasRejectedTarget = inProgress && command.target.recovery.pathRejected && !request.locked;
        request.rejectedTarget = command.target.position;
        const float transfer = (std::max)(settings.recovery.transferTime, settings.supportConfirmationTime);
        const float nominalDuration = PxClamp(settings.stepDuration, MinimumFootstepDuration, MaximumFootstepDuration);
        request.followingStepTime = (std::min)(nominalDuration * 1.5f, MaximumFootstepDuration) + transfer;
        if (inProgress)
        {
            const float motionTime = (std::min)(GetFootstepRemainingTime(command), MaximumFootstepDuration);
            request.firstStepTime = (std::max)(input.fixedDeltaTime, motionTime + (command.UsesSwingTrajectory() ? 0.0f : transfer));
        }
        else
        {
            const float remaining = SupportLandingTime(input, state, side);
            request.firstStepTime = std::isfinite(remaining) ? remaining : request.followingStepTime;
        }
        for (size_t foot = 0; foot < 2; ++foot)
        {
            request.feet[foot] = input.feet[foot].reach;
            FootstepReachInput& reach = request.feet[foot];
            reach.position = input.feet[foot].position;
            reach.stepOrigin = state.feet[foot].IsInProgress() ? state.feet[foot].startPosition : reach.position;
            reach.maximumDistance = settings.maximumStepLength;
            const float sign = (input.feet[foot].stanceOffset - input.feet[1 - foot].stanceOffset).dot(input.supportRight);
            reach.outward = input.supportRight * (sign >= 0 ? 1.0f : -1.0f);
            const FootstepCommand& footCommand = state.feet[foot];
            reach.stepStartOutward = footCommand.IsInProgress() ? footCommand.target.normalStepOutward : PxVec3(0);
            const float idleWidth = std::abs(sign);
            reach.minimumWidth = MinimumStanceWidth(idleWidth, settings);
        }
        const PxVec3 soleForward = normal.soleForward;
        request.checkTargetPose = [&input, &state, side, soleForward](const PxVec3& position) -> FootstepPoseCheck
        {
            if (!input.checkLandingPose)
            {
                FootstepPoseCheck check(FootstepPoseFailure::InvalidInput);
                check.inputIssue = FootstepPoseInputIssue::Validator;
                return check;
            }
            return input.checkLandingPose(side, position, state.groundNormal, soleForward);
        };
        normal.recovery = SelectFootstepRecovery(request, settings.recovery);
        normal.recovery.pathRejected = inProgress && command.target.recovery.pathRejected;
        if (!normal.recovery.hasTarget && inProgress)
        {
            // 이번 걸음의 모드에서 새 후보를 찾지 못하면 직전 착지점을 유지한다.
            normal.position = command.target.position;
            normal.soleForward = command.target.soleForward;
            normal.raw = command.target.raw;
            normal.recovery.mode = command.target.recovery.mode;
            normal.travelDistance = HorizontalDistance(input.feet[side].position, normal.position);
            normal.separationDistance = HorizontalDistance(input.feet[1 - side].position, normal.position);
        }
        else if (normal.recovery.status == FootstepRecoveryStatus::PoseRejected ||
            normal.recovery.status == FootstepRecoveryStatus::NoReach ||
            (normal.recovery.status == FootstepRecoveryStatus::Unavailable && std::isfinite(SupportLandingTime(input, state, side))))
        {
            // 유효한 회복 후보가 없으면 기본 자세의 목표로 새 걸음을 시작하지 않는다.
            normal.valid = false;
            normal.reason = FootstepReason::InvalidTarget;
        }
        if (normal.recovery.hasTarget)
        {
            normal.recovery.pathRejected = request.locked ? command.target.recovery.pathRejected :
                (request.hasRejectedTarget && (normal.recovery.target - request.rejectedTarget).magnitudeSquared() < .0001f);
            normal.position = normal.recovery.target;
            normal.travelDistance = HorizontalDistance(input.feet[side].position, normal.position);
            normal.separationDistance = HorizontalDistance(input.feet[1 - side].position, normal.position);
        }
        if (normal.recovery.mode != FootstepMode::Normal)
        {
            if (normal.recovery.hasTarget)
            {
                // 교차 분기의 최종 목표에 일반 딛기의 COM·간격 제한을 다시 적용하지 않는다.
                normal.raw = request.preferred;
            }
            normal.crossingLimited = false;
            normal.stanceWidthLimited = false;
            normal.landingCom.clamped = normal.landingCom.raw;
            normal.landingCom.enabled = false;
            normal.landingCom.limited = false;
            normal.landingCom.direction = FootstepLandingDirection::None;
        }
        return normal;
    }

    int SelectRequestedFoot(const FootstepInput& input, const FootstepSnapshot& state)
    {
        if (state.fallStepsRemaining > 0)
        {
            // 낙상 중에는 진행 중인 발을 먼저 착지시키고, 닿으면 반대발을 든다.
            for (size_t side = 0; side < state.feet.size(); ++side)
            {
                if (state.feet[side].IsInProgress())
                {
                    return static_cast<int>(side);
                }
            }
            if (state.followupFoot >= 0)
            {
                return state.followupFoot;
            }
            if (input.feet[0].grounded != input.feet[1].grounded)
            {
                return input.feet[0].grounded ? 1 : 0;
            }
        }
        if (input.requestedFoot >= 0 && input.requestedFoot < 2)
        {
            return input.requestedFoot;
        }
        // 착지 후 하중을 넘기는 동안에는 밀림이 다시 관측돼도 반대발을 먼저 검사한다.
        if (state.followupFoot >= 0)
        {
            return state.followupFoot;
        }
        // 새 충격이 없으면 이동 자체로 거리 순서가 바뀌어도 추가 명령을 만들지 않는다.
        if (state.IsInProgress() && !input.hasImpact)
        {
            return state.requestedFoot;
        }
        if (state.hasImpact)
        {
            int selected = -1;
            float closest = PX_MAX_F32;
            for (size_t side = 0; side < input.feet.size(); ++side)
            {
                const FootstepFootInput& foot = input.feet[side];
                if (foot.available && foot.position.isFinite())
                {
                    const float distance = HorizontalDistance(state.lastImpactPosition, foot.position);
                    if (distance < closest)
                    {
                        closest = distance;
                        selected = static_cast<int>(side);
                    }
                }
            }
            return selected;
        }
        // 충격 관측이 없는 초기 자세 오차에는 목표 오차가 큰 발로 명령한다.
        int selected = -1;
        float greatestDistance = MinimumStepDistance;
        for (size_t side = 0; side < state.candidates.size(); ++side)
        {
            const FootstepTarget& candidate = state.candidates[side];
            if (candidate.valid && candidate.travelDistance > greatestDistance)
            {
                greatestDistance = candidate.travelDistance;
                selected = static_cast<int>(side);
            }
        }
        return selected;
    }

    std::array<float, 2> MeasureFootLoads(const FootstepInput& input)
    {
        std::array<float, 2> loads{};
        if (std::isfinite(input.bodyWeight) && input.bodyWeight > 0)
        {
            const double denominator = static_cast<double>(input.bodyWeight) * input.fixedDeltaTime;
            for (size_t side = 0; side < input.feet.size(); ++side)
            {
                const FootstepFootInput& foot = input.feet[side];
                PxVec3 normal = foot.normal;
                if (HasLoadedContact(foot) && normal.isFinite() && normal.normalize() > 1e-6f && normal.y >= .70710678f)
                {
                    // 접촉 충격량의 수직 성분을 힘으로 바꾸고 전신 체중으로 정규화한다.
                    const float ratio = static_cast<float>(static_cast<double>(foot.normalImpulse) * normal.y / denominator);
                    loads[side] = std::isfinite(ratio) ? ratio : 0;
                }
            }
        }
        return loads;
    }

    void UpdateLoadTransfer(const FootstepInput& input, const FootstepSettings& settings,
        bool consecutiveSample, FootstepSnapshot& state)
    {
        FootstepLoadTransfer& transfer = state.loadTransfer;
        transfer.ready = false;
        bool landedThisStep = false;
        for (const FootstepCommand& command : state.feet)
        {
            landedThisStep = landedThisStep || command.justLanded;
        }
        if (!transfer.required || state.IsInProgress() || landedThisStep)
        {
            // 착지 충격 자체와 아직 이동 중인 발의 접촉은 다음 명령의 확인 시간에 넣지 않는다.
            transfer.confirmationTimes = {};
            return;
        }
        if (!consecutiveSample)
        {
            transfer.confirmationTimes = {};
        }
        for (size_t side = 0; side < input.feet.size(); ++side)
        {
            if (transfer.loadRatios[side] >= settings.supportLoadRatio * (1.0f - 1e-6f))
            {
                transfer.confirmationTimes[side] = (std::min)(settings.supportConfirmationTime,
                    transfer.confirmationTimes[side] + input.fixedDeltaTime);
            }
            else
            {
                transfer.confirmationTimes[side] = 0;
            }
        }
        if (state.requestedFoot >= 0 && state.requestedFoot < 2)
        {
            // 발 선택은 유지하고, 그 발을 들었을 때 남을 접촉의 실측 하중만 검사한다.
            const size_t receivingFoot = static_cast<size_t>(1 - state.requestedFoot);
            transfer.ready = transfer.confirmationTimes[receivingFoot] > 0 &&
                transfer.confirmationTimes[receivingFoot] + 1e-6f >= settings.supportConfirmationTime;
        }
    }
}

ImpactWarmupStep PARS::PlanImpactWarmupStep(const FootstepPolygon& hull, const PxVec3& com,
    const PxVec3& velocity, float maximumStride, float fixedDeltaTime)
{
    ImpactWarmupStep step;
    if (!com.isFinite() || !velocity.isFinite() || !std::isfinite(maximumStride) || maximumStride <= 0 ||
        !std::isfinite(fixedDeltaTime) || fixedDeltaTime <= 0)
    {
        return step;
    }
    const PxVec3 planarVelocity(velocity.x, 0, velocity.z);
    // 현재 투영 COM에서 속도 방향으로 지지 다각형의 어느 변을 가장 먼저 넘는지 구한다.
    constexpr float fastestSwing = .09f;
    float timeToEdge = MaximumFootstepDuration - fastestSwing;
    if (hull.size() >= 3)
    {
        for (size_t index = 0; index < hull.size(); ++index)
        {
            const PxVec3& corner = hull[index];
            const PxVec3 edge = hull[(index + 1) % hull.size()] - corner;
            const PxVec3 outward(edge.z, 0, -edge.x);
            const float margin = (corner - com).dot(outward);
            if (margin < -1e-5f * outward.magnitude())
            {
                timeToEdge = 0;
                break;
            }
            const float outwardSpeed = planarVelocity.dot(outward);
            if (outwardSpeed > 0)
            {
                timeToEdge = PxMin(timeToEdge, PxMax(margin, 0.0f) / outwardSpeed);
            }
        }
    }
    const float duration = fastestSwing + timeToEdge;
    step.duration = PxMax(1.0f, std::round(duration / fixedDeltaTime)) * fixedDeltaTime;

    const PxVec3 travel = planarVelocity * step.duration;
    const PxVec3 prediction = com + travel;
    const PxVec3 boundary = ClosestFootstepPoint(hull, prediction);
    const PxVec3 overrun(prediction.x - boundary.x, 0, prediction.z - boundary.z);
    // 영역 안에서는 이동 방향으로 짧게 디디고, 벗어나면 부족한 지지 쪽으로 보폭을 늘린다.
    const PxVec3 correction = travel * .35f + overrun;
    step.stride = correction * (maximumStride / (maximumStride + correction.magnitude()));
    return step;
}

float PARS::PlanCapsuleImpactTurn(float yawSpeed, float duration)
{
    if (!std::isfinite(yawSpeed) || !std::isfinite(duration) || duration <= 0)
    {
        return 0;
    }
    // 한 번의 두 발딛기에서 지지 다리가 따라갈 수 있는 회전은 최대 90도로 둔다.
    return PxClamp(yawSpeed * duration, -PxHalfPi, PxHalfPi);
}

FootstepLandingRegion PARS::BuildFootstepLandingRegion(const PxVec3& origin,
    const std::array<PxVec3, 4>& corners, const PxVec3& forward)
{
    FootstepLandingRegion result;
    result.origin = origin;
    if (!origin.isFinite())
    {
        return result;
    }
    PxVec3 horizontalForward(forward.x, 0, forward.z);
    if (!horizontalForward.isFinite() || horizontalForward.normalize() <= 1e-6f)
    {
        return result;
    }
    std::vector<PxVec3> points;
    points.reserve(corners.size());
    for (const PxVec3& corner : corners)
    {
        if (!corner.isFinite())
        {
            return result;
        }
        points.emplace_back(corner.x, origin.y, corner.z);
    }
    const std::vector<PxVec3> hull = BuildFootSupportHull(std::move(points));
    if (hull.size() != corners.size())
    {
        return result;
    }
    PxVec3 center(0);
    for (size_t index = 0; index < hull.size(); ++index)
    {
        result.corners[index] = hull[index];
        center += hull[index] - origin;
    }
    result.containsCom = IsInsideFootSupportHull(hull, origin);
    if (result.containsCom || center.normalize() <= 1e-6f)
    {
        // COM이 사각형 안이나 경계에 있으면 유일한 바깥 접선 부채꼴을 만들 수 없다.
        return result;
    }
    float minimumAngle = PX_MAX_F32;
    float maximumAngle = -PX_MAX_F32;
    PxVec3 minimumRay(0);
    PxVec3 maximumRay(0);
    for (const PxVec3& corner : hull)
    {
        PxVec3 ray = corner - origin;
        if (ray.normalize() <= 1e-6f)
        {
            return result;
        }
        // 발 중심 방향을 기준으로 비교해 월드 각도의 -180/180도 경계에서도 같은 끝점을 고른다.
        const float cross = center.x * ray.z - center.z * ray.x;
        const float angle = std::atan2(cross, center.dot(ray));
        if (angle < minimumAngle)
        {
            minimumAngle = angle;
            minimumRay = ray;
        }
        if (angle > maximumAngle)
        {
            maximumAngle = angle;
            maximumRay = ray;
        }
    }
    if (maximumAngle - minimumAngle <= 1e-6f || maximumAngle - minimumAngle >= PxPi)
    {
        return result;
    }
    result.centerRay = minimumRay + maximumRay;
    if (result.centerRay.normalize() <= 1e-6f)
    {
        return result;
    }
    const bool minimumIsFront = minimumRay.dot(horizontalForward) + 1e-6f >= maximumRay.dot(horizontalForward);
    result.frontRay = minimumIsFront ? minimumRay : maximumRay;
    result.backRay = minimumIsFront ? maximumRay : minimumRay;
    result.halfAngleRadians = (maximumAngle - minimumAngle) * .5f;
    result.valid = true;
    return result;
}

bool PARS::IsInsideFootstepLandingRegion(const FootstepLandingRegion& region, const PxVec3& point)
{
    if (!region.valid || !point.isFinite())
    {
        return false;
    }
    const PxVec3 delta(point.x - region.origin.x, 0, point.z - region.origin.z);
    if (!delta.isFinite())
    {
        return false;
    }
    const float cross = region.frontRay.x * region.backRay.z - region.frontRay.z * region.backRay.x;
    const float orientation = cross >= 0 ? 1.0f : -1.0f;
    // 월드 위치에 작은 변위를 다시 더할 때 생기는 오차를 미터 단위 경계 거리로 처리한다.
    const float tolerance = 1e-6f + std::numeric_limits<float>::epsilon() *
        (std::abs(region.origin.x) + std::abs(region.origin.z)) * 2.0f;
    const float frontDistance = orientation * (region.frontRay.x * delta.z - region.frontRay.z * delta.x);
    const float backDistance = orientation * (delta.x * region.backRay.z - delta.z * region.backRay.x);
    // COM 원점과 양쪽 경계는 허용하고 사각형을 향하는 열린 구간만 금지한다.
    return frontDistance > tolerance && backDistance > tolerance;
}

bool FootstepSnapshot::IsInProgress() const
{
    return feet[0].IsInProgress() || feet[1].IsInProgress();
}

bool FootstepSnapshot::HasLowPelvis() const
{
    return fallHeightRatio > 0 && fallHeightRatio < 1 && std::isfinite(pelvisHeightRatio) &&
        pelvisHeightRatio <= fallHeightRatio;
}

float FootstepSnapshot::GetMaximumInitialDistance() const
{
    float distance = 0;
    for (const FootstepCommand& command : feet)
    {
        if (command.IsInProgress())
        {
            distance = (std::max)(distance, command.initialDistance);
        }
    }
    return distance;
}

void FootstepPlanner::Reset()
{
    m_Snapshot = {};
    m_FallStepStart = 0;
    m_HasSample = false;
}

void FootstepPlanner::Abort(FootstepReason reason)
{
    if (!m_Snapshot.aborted)
    {
        ++m_Snapshot.abortCount;
    }
    m_Snapshot.aborted = true;
    m_Snapshot.fallStepsRemaining = 0;
    m_Snapshot.reason = reason;
    m_Snapshot.followupFoot = -1;
    m_Snapshot.candidates = {};
    m_Snapshot.loadTransfer = {};
    for (FootstepCommand& command : m_Snapshot.feet)
    {
        command.phase = FootstepPhase::Aborted;
        command.reason = reason;
        command.hasTarget = false;
        command.motion.valid = false;
        command.landingComDirection = FootstepLandingDirection::None;
    }
}

bool FootstepPlanner::UpdateFallSteps(const FootstepInput& input)
{
    const bool hasFloor = input.hasFloorProjection || !input.hull.empty() || input.feet[0].grounded || input.feet[1].grounded;
    const bool canStep = hasFloor && !input.pelvisGrounded && input.hasReference && input.hasCom && input.hasVelocity &&
        std::isfinite(input.fixedDeltaTime) && input.fixedDeltaTime > 0 && input.feet[0].available && input.feet[1].available &&
        input.feet[0].hasContactSample && input.feet[1].hasContactSample;
    if (m_Snapshot.fallStepsRemaining > 0)
    {
        // 발 들기와 착지를 기다릴 시간을 주되 헛디딘 다리가 지면을 계속 붙잡지 않게 한다.
        const double elapsed = static_cast<double>(input.completedStep - m_FallStepStart) * input.fixedDeltaTime;
        if (!canStep || elapsed >= 2.0 * MaximumFootstepDuration)
        {
            Abort(FootstepReason::RootSupportReleased);
            return false;
        }
    }
    else if (input.groundFall || (canStep && !input.rootReleased && input.idleAnimation &&
        (m_Snapshot.HasLowPelvis() || input.zone == FootSupportZone::Invalid)))
    {
        // 발을 갱신한 직후 골반 지지가 해제되는 틱에도 진행 중인 걸음은 이어간다.
        // 피격 등 다른 이유로 GroundFall에 들어오면 확정된 상태에서 같은 두 걸음을 시작한다.
        m_Snapshot.fallStepsStarted = true;
        if (!canStep)
        {
            Abort(m_Snapshot.HasLowPelvis() ? FootstepReason::LowPelvis : FootstepReason::RootSupportReleased);
            return false;
        }
        m_Snapshot.aborted = false;
        m_Snapshot.fallStepsRemaining = MaximumFallSteps;
        // 낙상 중에는 체중 이동을 기다리지 않고 이미 떠 있는 발부터 짚는다.
        m_Snapshot.followupFoot = -1;
        m_Snapshot.loadTransfer = {};
        m_FallStepStart = input.completedStep;
    }
    else if (m_Snapshot.HasLowPelvis())
    {
        Abort(FootstepReason::LowPelvis);
        return false;
    }
    return true;
}

float PARS::GetFootstepRemainingTime(const FootstepCommand& command)
{
    if (command.phase == FootstepPhase::Landed)
    {
        return 0.0f;
    }
    if (command.UsesSwingTrajectory())
    {
        return (std::max)(0.0f, command.motion.duration - command.motion.elapsedTime);
    }
    return (std::max)(0.0f, .5f * command.motion.duration - command.motion.takeoffElapsedTime) +
        command.motion.duration;
}

PxVec3 PARS::SampleFootstepPosition(const FootstepCommand& command, float timeAhead)
{
    const FootstepMotion& motion = command.motion;
    PxVec3 takeoff = command.takeoffPosition;
    float elapsed = motion.elapsedTime + timeAhead;
    if (!command.UsesSwingTrajectory())
    {
        const float remainingLift = (std::max)(0.0f, .5f * motion.duration - motion.takeoffElapsedTime);
        if (timeAhead <= remainingLift)
        {
            return command.startPosition + PxVec3(0, LiftHeight(motion, motion.takeoffElapsedTime + timeAhead), 0);
        }
        // 아직 확인되지 않은 실제 이륙 시점을 예언하지 않고, 들기 완료 후의 목표 경로를 검사한다.
        takeoff = command.startPosition + PxVec3(0, motion.initialHeight, 0);
        elapsed = timeAhead - remainingLift;
    }
    const float progress = motion.hasSupportDeadline ?
        PxClamp(motion.progress + timeAhead * motion.progressPerSecond, 0.0f, 1.0f) :
        PxClamp(elapsed / motion.duration, 0.0f, 1.0f);
    PxVec3 position = SwingPosition(command, takeoff, progress);
    const float overtime = (std::max)(0.0f, elapsed - motion.duration);
    position.y -= (std::min)(motion.maximumLandingLowering,
        motion.landingLowering + overtime * motion.landingLoweringSpeed);
    return position;
}

void FootstepPlanner::UpdateMotion(FootstepCommand& command, const FootstepFootInput& foot, const FootstepInput& input)
{
    FramePerformance::Scope swingTiming(FramePerformance::Category::SwingTrajectory);
    FootstepMotion& motion = command.motion;
    const PxVec3 horizontal = command.target.position - command.startPosition;
    const float lengthSquared = horizontal.x * horizontal.x + horizontal.z * horizontal.z;
    motion.remainingDistance = HorizontalDistance(foot.position, command.target.position);
    if (!foot.position.isFinite() || !std::isfinite(motion.remainingDistance))
    {
        return;
    }
    if (lengthSquared > MinimumStepDistance * MinimumStepDistance)
    {
        const PxVec3 actual = foot.position - command.startPosition;
        motion.measuredProgress = PxClamp((actual.x * horizontal.x + actual.z * horizontal.z) / lengthSquared, 0.0f, 1.0f);
    }
    else
    {
        motion.measuredProgress = motion.remainingDistance <= MinimumStepDistance ? 1.0f : 0.0f;
    }
    if (!command.UsesSwingTrajectory())
    {
        // 실제 이륙 전에는 수평으로 끌지 않고 위로 드는 목표를 유지한다.
        motion.height = LiftHeight(motion, motion.takeoffElapsedTime);
        motion.position = command.startPosition + PxVec3(0, motion.height, 0);
        motion.valid = motion.position.isFinite();
        return;
    }
    motion.height = SwingHeight(motion, motion.progress);
    motion.position = SwingPosition(command, command.takeoffPosition, motion.progress);
    if (command.hasTakenOff && motion.progress >= 1.0f)
    {
        const double elapsed = static_cast<double>(input.completedStep - command.trajectoryStartStep) * input.fixedDeltaTime;
        const double overtime = (std::max)(0.0, elapsed - static_cast<double>(motion.duration));
        const float searchTime = static_cast<float>((std::min)(overtime, static_cast<double>(input.fixedDeltaTime)));
        motion.landingLowering = (std::min)(motion.maximumLandingLowering, motion.landingLowering + motion.landingLoweringSpeed * searchTime);
        motion.position.y -= motion.landingLowering;
        const bool atLimit = motion.landingLowering >= motion.maximumLandingLowering || motion.landingLoweringSpeed == 0;
        motion.timeAtLandingLimit = atLimit ? motion.timeAtLandingLimit + searchTime : 0.0f;
    }
    motion.valid = motion.position.isFinite();
}

void FootstepPlanner::UpdateLandingSearch(size_t side, const FootstepInput& input, const FootstepSettings& settings)
{
    FootstepCommand& command = m_Snapshot.feet[side];
    const FootstepFootInput& foot = input.feet[side];
    const size_t other = 1 - side;
    const FootstepFootInput& support = input.feet[other];
    FootstepLoadTransfer& transfer = m_Snapshot.loadTransfer;
    FootstepMotion& motion = command.motion;
    const float measured = transfer.loadRatios[side];
    const bool searching = command.hasTakenOff && motion.progress >= 1.0f;
    const bool otherBearsWeight = transfer.loadRatios[other] >= settings.supportLoadRatio * (1.0f - 1e-6f);
    const bool standingOnOther = searching && otherBearsWeight && CanBalanceOnFoot(support, input, input.com);
    const float share = support.grounded && support.contactPosition.isFinite() ?
        FootSupportLoadFraction(support.contactPosition, measured > 0 ? foot.contactPosition : command.target.position, input.com) : 1.0f;
    const float requiredShare = standingOnOther ? 0.0f : share;
    // 이륙 전에는 실제로 누르는 만큼 분담하고, 착지 시한 뒤에는 빈 발의 몫을 지지발에 얹지 않는다.
    transfer.loadLimits[side] = (std::min)(1.0f, measured);
    if (searching && measured == 0)
    {
        transfer.loadLimits[other] = (std::min)(1.0f - requiredShare, transfer.loadRatios[other]);
    }
    motion.landingLoweringSpeed = settings.landingLoweringSpeed * (1.0f + requiredShare);
    motion.maximumLandingLowering = LandingLoweringLimit(foot, command.target.position, settings.maximumLandingLowering);
    UpdateMotion(command, foot, input);
    if (!motion.valid || m_Snapshot.fallStepsRemaining > 0 || !support.available || !support.hasContactSample ||
        motion.timeAtLandingLimit <= 0)
    {
        motion.unsupportedTimeAtLimit = 0;
        return;
    }
    // 끝까지 뻗은 뒤에도 접촉이 없을 때 현재·예측 COM 중 어느 쪽도 남은 발로 받칠 수 없으면 낙상한다.
    const PxVec3 predicted = input.com + input.velocity * settings.startPredictionTime;
    const bool canRecover = otherBearsWeight && CanBalanceOnFoot(support, input, predicted);
    if (!standingOnOther && !canRecover)
    {
        motion.unsupportedTimeAtLimit += (std::min)(motion.timeAtLandingLimit, input.fixedDeltaTime);
        if (motion.unsupportedTimeAtLimit >= MinimumFootstepDuration)
        {
            Abort(FootstepReason::MissedLanding);
        }
        return;
    }
    motion.unsupportedTimeAtLimit = 0;
    if (canRecover && motion.timeAtLandingLimit >= MinimumFootstepDuration && !command.returningToStance)
    {
        // 이륙을 관측했으면 원래 디딘 곳으로, 이미 공중에서 시작했으면 지지발 옆 기본 보폭으로 한 번 되짚는다.
        PxVec3 stanceTarget = command.startPosition;
        if (command.takeoffStep == command.startedStep)
        {
            stanceTarget = support.position + foot.stanceOffset - support.stanceOffset;
            stanceTarget.y -= support.normal.dot(stanceTarget - support.contactPosition) / support.normal.y;
        }
        ReturnToStance(command, stanceTarget, input, settings);
        transfer.loadLimits[other] = 1.0f;
    }
}

void FootstepPlanner::Update(const FootstepInput& input, const FootstepSettings& settings)
{
    if (m_HasSample && (input.revision != m_Snapshot.revision || input.completedStep < m_Snapshot.completedStep))
    {
        Reset();
    }
    if (m_HasSample && input.completedStep == m_Snapshot.completedStep)
    {
        return;
    }
    const bool consecutiveSample = m_HasSample && input.completedStep > m_Snapshot.completedStep &&
        input.completedStep - m_Snapshot.completedStep == 1;
    FootstepSnapshot& state = m_Snapshot;
    m_HasSample = true;
    state.completedStep = input.completedStep;
    state.revision = input.revision;
    state.hasPrediction = false;
    state.needsStep = false;
    state.startCom = {};
    state.candidates = {};
    state.loadTransfer.ready = false;
    const std::array<float, 2> previousLoads = state.loadTransfer.loadRatios;
    state.loadTransfer.loadRatios = {};
    state.loadTransfer.loadLimits = {{1.0f, 1.0f}};
    state.loadTransfer.measuredStanceForces = {{-1.0f, -1.0f}};
    for (FootstepCommand& command : state.feet)
    {
        command.justStarted = false;
        command.justLanded = false;
        command.hasTarget = false;
        command.motion.valid = false;
        command.motion.swingOutwardOffset = PxVec3(0);
        if (!consecutiveSample)
        {
            command.motion.unsupportedTimeAtLimit = 0;
        }
        if (!settings.pathAvoidanceEnabled)
        {
            command.target.recovery.pathRejected = false;
        }
        if (!settings.landingComClampEnabled)
        {
            command.landingComDirection = FootstepLandingDirection::None;
        }
    }
    const bool enteringGroundFall = input.active && input.automaticSupport && input.groundFall && !state.fallStepsStarted;
    if (state.aborted && (!enteringGroundFall || state.reason == FootstepReason::MissedLanding))
    {
        return;
    }
    state.fallHeightRatio = settings.fallHeightRatio;
    state.pelvisHeightRatio = std::numeric_limits<float>::quiet_NaN();
    float supportY = std::numeric_limits<float>::infinity();
    for (const FootstepFootInput& foot : input.feet)
    {
        if (HasLoadedContact(foot) && std::isfinite(foot.contactPosition.y))
        {
            supportY = (std::min)(supportY, foot.contactPosition.y);
        }
    }
    if (std::isfinite(supportY) && std::isfinite(input.pelvisY) &&
        std::isfinite(input.standingPelvisHeight) && input.standingPelvisHeight > 0)
    {
        state.pelvisHeightRatio = (input.pelvisY - supportY) / input.standingPelvisHeight;
    }
    if (input.active && input.automaticSupport && input.rootReleased && !enteringGroundFall && state.fallStepsRemaining == 0)
    {
        Abort(FootstepReason::RootSupportReleased);
        return;
    }
    if (!input.active || !input.automaticSupport || (!input.idleAnimation && !input.groundFall && state.fallStepsRemaining == 0))
    {
        state.feet = {};
        state.loadTransfer = {};
        state.hasImpact = false;
        state.hasGroundPlane = false;
        state.requestedFoot = -1;
        state.followupFoot = -1;
        state.fallStepsRemaining = 0;
        state.reason = !input.active ? FootstepReason::Inactive : !input.automaticSupport ?
            FootstepReason::AutomaticSupportRequired : FootstepReason::IdleRequired;
        if (!input.active && input.automaticSupport && input.idleAnimation && settings.recovery.enabled &&
            input.hasCom && input.hasVelocity && input.feet[0].reach.available &&
            input.feet[1].reach.available && ValidSettings(settings))
        {
            // 양발 대기 중에는 영역만 준비하며, 자세 탐색이나 이동 명령은 실행하지 않는다.
            UpdateGroundPlane(input, state);
            if (!state.hasGroundPlane && input.hull.size() >= 3 && std::isfinite(input.projectionHeight))
            {
                // 키네마틱 Idle의 미세한 바닥 간격은 레이 지면으로 미리 본다. 실제 접촉을 생성하지 않는다.
                state.groundPosition = PxVec3(input.com.x, input.projectionHeight, input.com.z);
                state.groundNormal = PxVec3(0, 1, 0);
                state.hasGroundPlane = true;
            }
            for (size_t side = 0; side < state.candidates.size(); ++side)
            {
                state.candidates[side] = MakeRecoveryTarget(input, settings, state, side, false,
                    MakeTarget(input, settings, state, side));
            }
        }
        return;
    }
    const bool validDeltaTime = std::isfinite(input.fixedDeltaTime) && input.fixedDeltaTime > 0;
    if (!UpdateFallSteps(input))
    {
        return;
    }
    if (!validDeltaTime || !ValidSettings(settings))
    {
        state.reason = FootstepReason::InvalidSettings;
        state.loadTransfer.confirmationTimes = {};
        return;
    }
    if (!input.hasCom || !input.hasVelocity || !input.com.isFinite() || !input.velocity.isFinite())
    {
        state.reason = FootstepReason::InvalidCom;
        state.loadTransfer.confirmationTimes = {};
        return;
    }
    state.loadTransfer.loadRatios = MeasureFootLoads(input);
    UpdateGroundPlane(input, state);
    if (input.hasImpact && input.impactPosition.isFinite())
    {
        state.lastImpactPosition = input.impactPosition;
        state.hasImpact = true;
    }
    for (size_t side = 0; side < state.feet.size(); ++side)
    {
        FootstepCommand& command = state.feet[side];
        const FootstepFootInput& foot = input.feet[side];
        if (command.IsInProgress())
        {
            const float remaining = SupportLandingTime(input, state, side);
            if (!command.returningToStance && std::isfinite(remaining))
            {
                UpdateSupportDeadline(command, input, remaining);
            }
            if (!command.hasTakenOff)
            {
                command.motion.takeoffElapsedTime = static_cast<float>(
                    static_cast<double>(input.completedStep - command.startedStep) * input.fixedDeltaTime);
            }
            if (!foot.available || !foot.hasContactSample)
            {
                command.motion.unsupportedTimeAtLimit = 0;
                command.reason = FootstepReason::NoContactSample;
                continue;
            }
            if (!foot.grounded)
            {
                if (!command.hasTakenOff)
                {
                    command.hasTakenOff = true;
                    command.takeoffStep = input.completedStep;
                    if (!command.motion.hasSupportDeadline)
                    {
                        command.trajectoryStartStep = input.completedStep;
                        command.takeoffPosition = command.motion.position;
                    }
                }
                command.phase = FootstepPhase::Airborne;
            }
            if (command.UsesSwingTrajectory())
            {
                FootstepMotion& motion = command.motion;
                const float elapsed = static_cast<float>(input.completedStep - command.trajectoryStartStep) * input.fixedDeltaTime;
                const float advanced = elapsed - motion.elapsedTime;
                motion.elapsedTime = (std::min)(elapsed, motion.duration);
                const float timeLeft = motion.duration - motion.elapsedTime;
                if (motion.hasSupportDeadline && timeLeft > 0)
                {
                    // 직전 틱에 지시한 진도까지 먼저 이동하고, 새 시한은 앞으로 남은 구간에만 적용한다.
                    motion.progress = PxClamp(motion.progress + advanced * motion.progressPerSecond, 0.0f, 1.0f);
                    motion.progressPerSecond = (1.0f - motion.progress) / timeLeft;
                }
                else
                {
                    motion.progress = motion.elapsedTime / motion.duration;
                }
                motion.landingTargetLocked = motion.landingTargetLocked || motion.progress >= motion.landingLockProgress;
            }
            const bool bearingWeight = consecutiveSample && previousLoads[side] > 0 &&
                state.loadTransfer.loadRatios[side] >= settings.supportLoadRatio;
            if (HasLandingContact(command, foot, settings, bearingWeight, state.fallStepsRemaining > 0))
            {
                command.phase = FootstepPhase::Landed;
                command.reason = FootstepReason::Landed;
                command.justLanded = true;
                command.landingComDirection = FootstepLandingDirection::None;
                command.motion.landingError = HorizontalDistance(foot.position, command.target.position);
                if (command.motion.hasSupportDeadline)
                {
                    const float actualTime = static_cast<float>(input.completedStep - command.trajectoryStartStep) * input.fixedDeltaTime;
                    command.motion.landingTimeError = actualTime - command.motion.duration;
                }
                command.motion.hasLandingError = std::isfinite(command.motion.landingError);
                command.motion.remainingDistance = command.motion.landingError;
                ++state.landingCount;
                state.followupFoot = static_cast<int>(1 - side);
                if (state.fallStepsRemaining > 0)
                {
                    --state.fallStepsRemaining;
                    if (state.fallStepsRemaining == 0)
                    {
                        Abort(FootstepReason::RootSupportReleased);
                        return;
                    }
                    m_FallStepStart = input.completedStep;
                }
            }
        }
        state.candidates[side] = MakeTarget(input, settings, state, side);
    }
    state.requestedFoot = SelectRequestedFoot(input, state);
    if (state.requestedFoot < 0 && settings.recovery.enabled &&
        input.feet[0].reach.available && input.feet[1].reach.available)
    {
        float greatestDistance = MinimumStepDistance;
        for (size_t side = 0; side < state.candidates.size(); ++side)
        {
            const PxVec3 preferred = state.candidates[side].landingCom.raw +
                input.feet[side].stanceOffset * settings.stanceScale;
            const float distance = HorizontalDistance(input.feet[side].position, preferred);
            if (state.candidates[side].valid && distance > greatestDistance)
            {
                greatestDistance = distance;
                state.requestedFoot = static_cast<int>(side);
            }
        }
    }
    FootstepLandingDirection previousDirection = FootstepLandingDirection::None;
    if (state.requestedFoot >= 0 && state.requestedFoot < static_cast<int>(state.feet.size()))
    {
        const FootstepCommand& command = state.feet[static_cast<size_t>(state.requestedFoot)];
        if (command.IsInProgress())
        {
            previousDirection = command.landingComDirection;
        }
    }
    // 발을 먼저 고른 뒤 같은 지지발 제한을 시작 예측과 실제 시작 판정에 함께 적용한다.
    state.startCom = PredictCom(input, settings, settings.startPredictionTime, input.projectionHeight,
        state.requestedFoot, previousDirection);
    state.predictedCom = state.startCom.clamped;
    state.hasPrediction = state.startCom.valid;
    const bool validArea = input.zone != FootSupportZone::Invalid && input.hull.size() >= 3;
    const bool canCheckBalance = state.hasPrediction && validArea;
    state.needsStep = state.hasPrediction && (state.fallStepsRemaining > 0 ||
        (validArea && !IsInsideFootSupportHull(input.hull, state.predictedCom)));
    state.reason = !state.hasPrediction ? FootstepReason::InvalidCom : !validArea ? FootstepReason::NoSupportArea :
        state.needsStep ? FootstepReason::ValidTarget : FootstepReason::PredictedInside;
    if (state.requestedFoot >= 0 && state.requestedFoot < 2)
    {
        const size_t side = static_cast<size_t>(state.requestedFoot);
        // 시작 COM 보정 결과를 판단 계층의 입력으로 사용하지 않는다.
        const bool rawNeedsStep = canCheckBalance && !IsInsideFootSupportHull(input.hull, state.startCom.raw);
        state.candidates[side] = MakeRecoveryTarget(input, settings, state, side,
            rawNeedsStep || state.needsStep, state.candidates[side]);
        const FootstepRecoverySnapshot& recovery = state.candidates[side].recovery;
        if (rawNeedsStep && recovery.hasTarget)
        {
            state.needsStep = true;
            state.reason = FootstepReason::ValidTarget;
        }
        if (canCheckBalance && !rawNeedsStep && !state.needsStep)
        {
            state.followupFoot = -1;
        }
    }
    UpdateLoadTransfer(input, settings, consecutiveSample, state);
    for (size_t side = 0; side < state.feet.size(); ++side)
    {
        FootstepCommand& command = state.feet[side];
        const FootstepFootInput& foot = input.feet[side];
        const FootstepTarget& candidate = state.candidates[side];
        if (!command.IsInProgress())
        {
            // 착지 직후에도 새 접촉이 하중을 인계받는 동안 측정한 반력만큼 가중한다.
            if (command.phase == FootstepPhase::Landed && (command.justLanded || state.followupFoot == static_cast<int>(1 - side)) &&
                input.feet[1 - side].grounded && foot.grounded)
            {
                state.loadTransfer.loadLimits[side] = (std::min)(1.0f, state.loadTransfer.loadRatios[side]);
            }
            if (command.justLanded || state.requestedFoot != static_cast<int>(side) || !state.needsStep)
            {
                continue;
            }
            if (state.fallStepsRemaining > 0 && (!input.feet[1 - side].grounded ||
                (foot.grounded && state.feet[1 - side].justLanded)))
            {
                continue;
            }
            command.reason = candidate.reason;
            if (!candidate.valid)
            {
                continue;
            }
            if (!foot.hasContactSample)
            {
                command.reason = FootstepReason::NoContactSample;
                continue;
            }
            if (!std::isfinite(foot.calfLength) || foot.calfLength <= 0)
            {
                command.reason = FootstepReason::NoCalfLength;
                continue;
            }
            const bool landingFreeFoot = state.fallStepsRemaining > 0 && !foot.grounded;
            if (candidate.travelDistance <= MinimumStepDistance && !landingFreeFoot)
            {
                command.reason = FootstepReason::NoStepDistance;
                continue;
            }
            if (state.loadTransfer.required && !state.loadTransfer.ready)
            {
                command.reason = FootstepReason::WaitingSupportLoad;
                continue;
            }
            command = {};
            command.startedStep = input.completedStep;
            command.takeoffStep = input.completedStep;
            command.trajectoryStartStep = input.completedStep;
            command.startPosition = foot.position;
            command.takeoffPosition = foot.position;
            command.initialTarget = candidate.position;
            command.initialDistance = candidate.travelDistance;
            AssignTarget(command, candidate);
            command.phase = foot.grounded ? FootstepPhase::AwaitingTakeoff : FootstepPhase::Airborne;
            command.hasTakenOff = !foot.grounded;
            command.justStarted = true;
            command.motion.heightLimit = foot.calfLength;
            command.motion.initialHeight = landingFreeFoot ? 0.0f : (std::min)((std::max)(
                command.initialDistance * settings.liftHeightScale, settings.minimumLiftHeight), foot.calfLength);
            const PxVec3 forward(-input.supportRight.z, 0, input.supportRight.x);
            if (forward.isFinite() && command.initialDistance > MinimumStepDistance)
            {
                const float backward = PxClamp((foot.position - candidate.position).dot(forward.getNormalized()) /
                    command.initialDistance, 0.0f, 1.0f);
                command.motion.liftTimeRatio = 1.0f + backward * (settings.backwardLiftTimeRatio - 1.0f);
            }
            const float remaining = SupportLandingTime(input, state, side);
            command.motion.hasSupportDeadline = std::isfinite(remaining);
            command.motion.duration = command.motion.hasSupportDeadline ? remaining :
                PxClamp(settings.stepDuration, MinimumFootstepDuration, MaximumFootstepDuration);
            command.motion.progressPerSecond = 1.0f / command.motion.duration;
            command.motion.landingLockProgress = settings.landingLockProgress;
            ++state.startCount;
            state.followupFoot = -1;
            state.loadTransfer.required = state.fallStepsRemaining == 0;
            state.loadTransfer.ready = false;
            state.loadTransfer.confirmationTimes = {};
        }
        if (!foot.available || !foot.hasContactSample)
        {
            continue;
        }
        const bool sameMode = candidate.recovery.mode == command.target.recovery.mode;
        const bool switchToCross = !sameMode && candidate.recovery.status == FootstepRecoveryStatus::Feasible &&
            CanReconsiderNormalStep(command, foot);
        const bool keepRecoveryTarget = settings.recovery.enabled && command.target.recovery.hasTarget &&
            !candidate.recovery.hasTarget;
        if (!command.returningToStance && !command.motion.landingTargetLocked && !keepRecoveryTarget && candidate.valid && (sameMode || switchToCross))
        {
            AssignTarget(command, candidate);
            if (switchToCross)
            {
                command.landingComDirection = FootstepLandingDirection::None;
            }
            else if (candidate.landingCom.enabled && candidate.landingCom.direction != FootstepLandingDirection::None)
            {
                command.landingComDirection = candidate.landingCom.direction;
            }
        }
        else if (!command.returningToStance && command.motion.landingTargetLocked && command.motion.progress < 1 && state.hasGroundPlane)
        {
            command.target.position.y -= state.groundNormal.dot(command.target.position - state.groundPosition) / state.groundNormal.y;
            command.target.normal = state.groundNormal;
        }
        if (!command.target.valid)
        {
            command.reason = candidate.reason;
            continue;
        }
        command.hasTarget = true;
        command.reason = command.phase == FootstepPhase::Airborne ? FootstepReason::InFlight : FootstepReason::WaitingTakeoff;
        command.motion.swingOutwardOffset = PredictSwingOutwardOffset(input, settings, state, side);
        UpdateLandingSearch(side, input, settings);
        if (state.aborted)
        {
            return;
        }
        const size_t stanceSide = 1 - side;
        const FootstepFootInput& stance = input.feet[stanceSide];
        if (command.hasTakenOff && !foot.grounded && command.motion.progress < 1.0f &&
            stance.available && stance.hasContactSample && stance.grounded && std::isfinite(input.bodyWeight) && input.bodyWeight > 0)
        {
            // 실제 이륙부터 착지 시한까지, 되짚기를 시작한 틱까지 포함해 실측 수직력을 관절 보상에 쓴다.
            state.loadTransfer.measuredStanceForces[stanceSide] = input.bodyWeight * state.loadTransfer.loadRatios[stanceSide];
        }
    }
    if (state.needsStep && !state.IsInProgress())
    {
        state.reason = state.requestedFoot >= 0 ? state.feet[state.requestedFoot].reason :
            state.hasGroundPlane ? FootstepReason::NoFootRequest : FootstepReason::NoGroundPlane;
    }
}

void FootstepPlanner::ReportRecoveryPath(size_t side, const PxVec3& target, bool accepted)
{
    if (side >= m_Snapshot.feet.size())
    {
        return;
    }
    FootstepCommand& command = m_Snapshot.feet[side];
    if (command.IsInProgress() && command.target.recovery.hasTarget &&
        (target - command.target.position).magnitudeSquared() < 1e-8f)
    {
        command.target.recovery.pathRejected = !accepted;
        if (m_Snapshot.candidates[side].recovery.hasTarget &&
            (m_Snapshot.candidates[side].position - target).magnitudeSquared() < 1e-8f)
        {
            m_Snapshot.candidates[side].recovery.pathRejected = !accepted;
        }
    }
}

const char* PARS::FootstepPhaseLabel(FootstepPhase phase)
{
    switch (phase)
    {
    case FootstepPhase::Idle:
        return u8"대기";
    case FootstepPhase::AwaitingTakeoff:
        return u8"이륙 대기";
    case FootstepPhase::Airborne:
        return u8"공중 이동";
    case FootstepPhase::Landed:
        return u8"착지";
    case FootstepPhase::Aborted:
        return u8"중단";
    default:
        return u8"알 수 없음";
    }
}

const char* PARS::FootstepReasonLabel(FootstepReason reason)
{
    switch (reason)
    {
    case FootstepReason::NotEvaluated:
        return u8"아직 평가하지 않음";
    case FootstepReason::ValidTarget:
        return u8"유효한 착지 후보";
    case FootstepReason::Inactive:
        return u8"액티브 레그돌 아님";
    case FootstepReason::AutomaticSupportRequired:
        return u8"자동 지지 기능 필요";
    case FootstepReason::IdleRequired:
        return u8"Idle 애니메이션 필요";
    case FootstepReason::InvalidSettings:
        return u8"잘못된 설정 또는 시간";
    case FootstepReason::InvalidCom:
        return u8"유효한 COM 정보 없음";
    case FootstepReason::NoSupportArea:
        return u8"유효한 지면 영역 없음";
    case FootstepReason::NoReference:
        return u8"Idle 발 기준 없음";
    case FootstepReason::NoCalfLength:
        return u8"유효한 종아리 길이 없음";
    case FootstepReason::NoStepDistance:
        return u8"이동 거리 없음";
    case FootstepReason::NoContactSample:
        return u8"해당 발의 접촉 관측 없음";
    case FootstepReason::PredictedInside:
        return u8"예측 COM이 영역 안";
    case FootstepReason::NoFootRequest:
        return u8"발 이동 명령 없음";
    case FootstepReason::NoGroundPlane:
        return u8"관측한 지면 평면 없음";
    case FootstepReason::InvalidTarget:
        return u8"유효하지 않은 목표";
    case FootstepReason::WaitingTakeoff:
        return u8"해당 발의 이륙 대기";
    case FootstepReason::InFlight:
        return u8"해당 발의 이동 진행";
    case FootstepReason::Landed:
        return u8"해당 발의 실제 접촉 확인";
    case FootstepReason::LowPelvis:
        return u8"실제 지지면 기준 골반 높이 부족";
    case FootstepReason::MissedLanding:
        return u8"착지 실패 · 남은 지지발로 균형 유지 불가";
    case FootstepReason::RootSupportReleased:
        return u8"골반 보조 해제";
    case FootstepReason::WaitingSupportLoad:
        return u8"착지 후 지지 하중 확인 대기";
    default:
        return u8"알 수 없음";
    }
}
