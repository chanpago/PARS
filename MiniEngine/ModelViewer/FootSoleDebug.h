#pragma once

#include "FootDebugDisplaySettings.h"
#include "PhysicsWorld.h"
#include <cstdint>
#include <functional>
#include <string>

struct ImVec2;

namespace PARS
{
    class SkeletalMeshComponent;
}

// 실행 중인 물리 정보를 표시하며 표시 여부는 물리 관측에 영향을 주지 않는다.
class FootSoleDebug
{
public:
    bool LoadProjectionSettings(const std::wstring& path, PARS::SkeletalMeshComponent& mesh);
    bool DrawUI(PARS::SkeletalMeshComponent& mesh, const std::function<bool()>& saveDisplaySettings,
        const std::function<void()>& drawBufferSettings = {});
    void DrawLandingCandidateToggle();
    void DrawContactOverlay(const std::string& text, bool touching, const ImVec2& sceneOrigin, const ImVec2& sceneSize) const;
    void BuildLines(const PARS::SkeletalMeshComponent& mesh, std::vector<physx::PxDebugLine>& lines) const;
    void BuildLandingCandidateLines(const PARS::SkeletalMeshComponent& mesh, std::vector<physx::PxDebugLine>& lines) const;
    void BuildRegionTriangles(const PARS::SkeletalMeshComponent& mesh,
        std::vector<physx::PxDebugTriangle>& triangles) const;
    static void BuildLandingPlanOverlay(const PARS::SkeletalMeshComponent& mesh,
        std::vector<physx::PxDebugTriangle>& triangles, std::vector<physx::PxDebugLine>& lines);

public:
    uint32_t GetLegContacts(PARS::SkeletalMeshComponent* dummy, std::string& text) const;
    static std::string GetFollowedAnimationText(const PARS::SkeletalMeshComponent& mesh);
    std::string GetLegPredictionText(const PARS::SkeletalMeshComponent& mesh) const;
    void SetVisible(bool visible)
    {
        m_Display.visible = visible;
    }
    bool IsVisible() const
    {
        return m_Display.visible;
    }
    void SetDisplaySettings(const FootSoleDisplaySettings& settings)
    {
        m_Display = settings;
    }
    const FootSoleDisplaySettings& GetDisplaySettings() const
    {
        return m_Display;
    }

private:
    std::wstring m_ProjectionSettingsPath;
    std::string m_ProjectionSettingsMessage;
    FootSoleDisplaySettings m_Display;
};
