#include "FootProjectionSettings.h"
#include "FootDebugDisplaySettings.h"
#include "Components/SkeletalMeshComponent.h"
#pragma warning(push)
#pragma warning(disable : 4100)
#include "json.hpp"
#pragma warning(pop)
#include <cerrno>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace PARS
{
    // 이 패널에서 편집하는 값만 기록해 나머지 물리 설정은 현재 메시의 값을 따른다.
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FootstepRecoverySettings, enabled, maximumSteps, oneStepCaptureScale,
        transferTime, frontAngleDegrees, backAngleDegrees)
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FootstepSettings, recovery, pathAvoidanceEnabled, minimumStanceWidthRatio,
        landingComClampEnabled, landingComClampHysteresisDegrees, preventCrossing, fallHeightRatio, stepDuration,
        minimumLiftHeight, landingLockProgress, landingLoweringSpeed, maximumLandingLowering)
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(StandingSupportSettings, ankleDriveBoost, limitFootTilt,
        footTiltLimitStartDegrees, footTiltLimitDegrees)
    NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(HorizontalBalanceSettings, enabled, frequency, dampingRatio, maximumAcceleration)
}

namespace
{
    using Json = nlohmann::json;
    constexpr std::array<const char*, 2> SoleNames{"left", "right"};

    bool ReadFile(const std::wstring& path, Json& data)
    {
        std::ifstream file(path.c_str());
        if (!file)
        {
            if (errno == ENOENT)
            {
                return false;
            }
            throw std::runtime_error(u8"설정 파일을 열 수 없습니다.");
        }
        data = Json::parse(file);
        if (data.at("version") != 1)
        {
            throw std::runtime_error(u8"지원하지 않는 설정 파일 버전입니다.");
        }
        return true;
    }

    template<class T>
    void ReadGroup(const Json& data, const char* name, T& settings)
    {
        if (data.contains(name))
        {
            Json current = settings;
            current.merge_patch(data.at(name));
            current.get_to(settings);
        }
    }

    bool InRange(float value, float low, float high)
    {
        return value >= low && value <= high;
    }

    void ValidateTuning(float arm, const PARS::FootstepSettings& step, const PARS::StandingSupportSettings& standing,
        const PARS::HorizontalBalanceSettings& horizontal)
    {
        const PARS::FootstepRecoverySettings& recovery = step.recovery;
        if (!InRange(arm, 0, 1) || !InRange(step.minimumStanceWidthRatio, 0, 1) ||
            !(step.fallHeightRatio > 0 && step.fallHeightRatio < 1) || !InRange(step.landingLockProgress, .5f, 1) ||
            !(step.landingComClampHysteresisDegrees >= 0 && step.landingComClampHysteresisDegrees < 90) ||
            !std::isfinite(step.stepDuration) || step.stepDuration <= 0 ||
            !std::isfinite(step.minimumLiftHeight) || step.minimumLiftHeight <= 0 ||
            !std::isfinite(step.landingLoweringSpeed) || step.landingLoweringSpeed < 0 ||
            !std::isfinite(step.maximumLandingLowering) || step.maximumLandingLowering < 0 ||
            recovery.maximumSteps < 1 || recovery.maximumSteps > 3 || !std::isfinite(recovery.oneStepCaptureScale) ||
            recovery.oneStepCaptureScale < 1 || !std::isfinite(recovery.transferTime) || recovery.transferTime < 0 ||
            !(recovery.frontAngleDegrees >= 0 && recovery.frontAngleDegrees < 80) ||
            !(recovery.backAngleDegrees >= 0 && recovery.backAngleDegrees < 80) ||
            !InRange(standing.ankleDriveBoost, 0, 1) || !InRange(standing.footTiltLimitStartDegrees, 0, 90) ||
            !InRange(standing.footTiltLimitDegrees, 0, 90) || standing.footTiltLimitDegrees <= standing.footTiltLimitStartDegrees ||
            !std::isfinite(horizontal.frequency) || horizontal.frequency <= 0 ||
            !std::isfinite(horizontal.dampingRatio) || horizontal.dampingRatio < 0 ||
            !std::isfinite(horizontal.maximumAcceleration) || horizontal.maximumAcceleration < 0)
        {
            throw std::runtime_error(u8"발딛기 또는 균형 설정이 유효 범위를 벗어났습니다.");
        }
    }

    DirectX::XMFLOAT3 ReadVector(const Json& data)
    {
        if (!data.is_array() || data.size() != 3)
        {
            throw std::runtime_error(u8"발바닥 위치와 회전에는 세 성분이 필요합니다.");
        }
        return DirectX::XMFLOAT3(data.at(0).get<float>(), data.at(1).get<float>(), data.at(2).get<float>());
    }

    void ValidateSole(const PARS::FootSoleSettings& sole)
    {
        if (!std::isfinite(sole.halfWidth) || sole.halfWidth <= 0 || !std::isfinite(sole.halfLength) || sole.halfLength <= 0 ||
            !std::isfinite(sole.offset.x) || !std::isfinite(sole.offset.y) || !std::isfinite(sole.offset.z) ||
            !std::isfinite(sole.rotation.x) || !std::isfinite(sole.rotation.y) || !std::isfinite(sole.rotation.z))
        {
            throw std::runtime_error(u8"발바닥 크기, 위치 또는 회전이 유효하지 않습니다.");
        }
    }

    PARS::FootSoleSettings ReadSole(const Json& data)
    {
        PARS::FootSoleSettings sole;
        data.at("halfWidth").get_to(sole.halfWidth);
        data.at("halfLength").get_to(sole.halfLength);
        sole.offset = ReadVector(data.at("offset"));
        sole.rotation = ReadVector(data.at("rotation"));
        ValidateSole(sole);
        return sole;
    }

    Json Capture(const PARS::SkeletalMeshComponent& mesh)
    {
        const PARS::FootSupport& support = mesh.GetFootSupport();
        ValidateTuning(mesh.GetArmDriveStrength(), support.GetFootstepSettings(), mesh.GetStandingSupportSettings(),
            mesh.GetHorizontalBalanceSettings());
        Json data = {{"version", 1}, {"bufferDistanceScale", support.GetBufferScale()},
            {"footstep", support.GetFootstepSettings()}, {"standing", mesh.GetStandingSupportSettings()},
            {"horizontal", mesh.GetHorizontalBalanceSettings()}, {"fallingAnimation", mesh.IsFallingAnimationEnabled()},
            {"armDriveStrength", mesh.GetArmDriveStrength()}, {"soles", Json::object()}};
        for (size_t side = 0; side < SoleNames.size(); ++side)
        {
            const PARS::FootSoleSettings* sole = support.GetConfiguredSole(side);
            if (sole)
            {
                ValidateSole(*sole);
                data["soles"][SoleNames[side]] = {{"halfWidth", sole->halfWidth}, {"halfLength", sole->halfLength},
                    {"offset", {sole->offset.x, sole->offset.y, sole->offset.z}},
                    {"rotation", {sole->rotation.x, sole->rotation.y, sole->rotation.z}}};
            }
        }
        return data;
    }

    void Apply(const Json& data, PARS::SkeletalMeshComponent& mesh, bool bufferOnly)
    {
        PARS::FootSupport& support = mesh.GetFootSupport();
        const float scale = data.at("bufferDistanceScale").get<float>();
        if (!InRange(scale, 1.01f, 10.0f))
        {
            throw std::runtime_error(u8"B 거리 배율은 1.01~10이어야 합니다.");
        }
        if (bufferOnly)
        {
            support.SetBufferScale(scale);
            return;
        }
        // 전체 파일을 먼저 해석해 일부 항목만 적용된 상태로 남지 않게 한다.
        PARS::FootstepSettings step = support.GetFootstepSettings();
        PARS::StandingSupportSettings standing = mesh.GetStandingSupportSettings();
        PARS::HorizontalBalanceSettings horizontal = mesh.GetHorizontalBalanceSettings();
        ReadGroup(data, "footstep", step);
        ReadGroup(data, "standing", standing);
        ReadGroup(data, "horizontal", horizontal);
        const bool falling = data.value("fallingAnimation", mesh.IsFallingAnimationEnabled());
        const float arm = data.value("armDriveStrength", mesh.GetArmDriveStrength());
        ValidateTuning(arm, step, standing, horizontal);
        std::array<PARS::FootSoleSettings, 2> soles{};
        std::array<bool, 2> hasSole{};
        if (data.contains("soles"))
        {
            const Json& saved = data.at("soles");
            if (!saved.is_object())
            {
                throw std::runtime_error(u8"발별 설정 형식이 올바르지 않습니다.");
            }
            for (size_t side = 0; side < soles.size(); ++side)
            {
                if (saved.contains(SoleNames[side]))
                {
                    soles[side] = ReadSole(saved.at(SoleNames[side]));
                    hasSole[side] = true;
                }
            }
        }
        support.SetBufferScale(scale);
        support.GetFootstepSettings() = step;
        mesh.GetStandingSupportSettings() = standing;
        mesh.GetHorizontalBalanceSettings() = horizontal;
        mesh.SetFallingAnimationEnabled(falling);
        mesh.SetArmDriveStrength(arm);
        if (data.contains("soles"))
        {
            if (!hasSole[0] || !hasSole[1])
            {
                // 저장 시 초기화한 발은 다음 물리 갱신에서 PA 기본 영역을 다시 구한다.
                support.ResetSoles();
            }
            for (size_t side = 0; side < soles.size(); ++side)
            {
                if (hasSole[side])
                {
                    support.SetSoleSettings(side, soles[side]);
                }
            }
        }
    }
}

bool FootProjectionSettings::Load(const std::wstring& path, PARS::SkeletalMeshComponent& mesh, std::string& message, bool bufferOnly)
{
    message.clear();
    try
    {
        Json data;
        if (!ReadFile(path, data))
        {
            if (bufferOnly)
            {
                message = u8"저장된 B 거리 배율이 없습니다.";
            }
            return !bufferOnly;
        }
        // 초기 더미 설정 파일에는 버전과 B 거리 배율 두 항목만 있다.
        const bool scaleOnly = bufferOnly || data.size() == 2;
        Apply(data, mesh, scaleOnly);
        message = scaleOnly ? u8"B 거리 배율을 불러왔습니다." : u8"저장된 발바닥 / 지면 투영 설정을 불러왔습니다.";
        return true;
    }
    catch (const std::exception& error)
    {
        message = u8"발 설정을 불러오지 못했습니다. " + std::string(error.what());
        return false;
    }
}

bool FootProjectionSettings::Save(const std::wstring& path, const PARS::SkeletalMeshComponent& mesh, std::string& message, bool bufferOnly)
{
    try
    {
        Json data;
        if (bufferOnly)
        {
            // 기존 B 배율 버튼은 같은 파일의 다른 저장값을 보존한다.
            ReadFile(path, data);
            data["version"] = 1;
            data["bufferDistanceScale"] = mesh.GetFootSupport().GetBufferScale();
        }
        else
        {
            data = Capture(mesh);
        }
        if (!WriteFootSettingsFile(path, data.dump(4)))
        {
            throw std::runtime_error(u8"설정 파일을 쓸 수 없습니다.");
        }
        message = bufferOnly ? u8"B 거리 배율을 저장했습니다." : u8"발바닥 / 지면 투영 설정을 저장했습니다.";
        return true;
    }
    catch (const std::exception& error)
    {
        message = u8"발 설정을 저장하지 못했습니다. " + std::string(error.what());
        return false;
    }
}
