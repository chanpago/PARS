#include "FootDebugDisplaySettings.h"
#pragma warning(push)
#pragma warning(disable : 4100)
#include "json.hpp"
#pragma warning(pop)
#include <Windows.h>
#include <cerrno>
#include <fstream>

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FootSoleDisplaySettings, visible, rays, hull, centerOfMass, buffer,
    footstep, landingComClamp, landingFoot, landingCandidates, recoveryRegions)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(FootDebugDisplaySettings, player, dummy, movementCapsule,
    bodyImpactCapsule, dummyFootState, contactOverlay)

bool FootSoleDisplaySettings::operator==(const FootSoleDisplaySettings& other) const
{
    return visible == other.visible && rays == other.rays && hull == other.hull &&
        centerOfMass == other.centerOfMass && buffer == other.buffer && footstep == other.footstep &&
        landingComClamp == other.landingComClamp && landingFoot == other.landingFoot &&
        landingCandidates == other.landingCandidates && recoveryRegions == other.recoveryRegions;
}

bool FootDebugDisplaySettings::operator==(const FootDebugDisplaySettings& other) const
{
    return player == other.player && dummy == other.dummy && movementCapsule == other.movementCapsule &&
        bodyImpactCapsule == other.bodyImpactCapsule && dummyFootState == other.dummyFootState &&
        contactOverlay == other.contactOverlay;
}

bool FootDebugDisplaySettings::Load(const std::wstring& path, std::string& message)
{
    message.clear();
    std::ifstream file(path.c_str());
    if (!file)
    {
        if (errno == ENOENT)
        {
            return true;
        }
        message = u8"발 표시 설정 파일을 열 수 없습니다.";
        return false;
    }
    try
    {
        const nlohmann::json saved = nlohmann::json::parse(file);
        if (saved.at("version") != 1)
        {
            message = u8"지원하지 않는 발 표시 설정 파일 버전입니다.";
            return false;
        }
        // 누락된 항목은 현재 값으로 채우고, 전체를 읽은 뒤에만 적용한다.
        nlohmann::json settings = *this;
        settings.merge_patch(saved);
        *this = settings.get<FootDebugDisplaySettings>();
        return true;
    }
    catch (const nlohmann::json::exception&)
    {
        message = u8"발 표시 설정 파일의 내용을 읽을 수 없습니다.";
        return false;
    }
}

bool WriteFootSettingsFile(const std::wstring& path, const std::string& contents)
{
    const std::wstring temporary = path + L".tmp." + std::to_wstring(GetCurrentProcessId()) +
        L"." + std::to_wstring(GetCurrentThreadId());
    std::ofstream file(temporary.c_str(), std::ios::trunc);
    file << contents << '\n';
    file.close();
    if (!file || !MoveFileExW(temporary.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
    {
        DeleteFileW(temporary.c_str());
        return false;
    }
    return true;
}

bool FootDebugDisplaySettings::Save(const std::wstring& path, std::string& message) const
{
    nlohmann::json settings = *this;
    settings["version"] = 1;
    if (!WriteFootSettingsFile(path, settings.dump(4)))
    {
        message = u8"발 표시 설정을 저장하지 못했습니다. 파일 쓰기 권한을 확인해 주세요.";
        return false;
    }
    message = u8"발 표시 설정을 저장했습니다.";
    return true;
}
