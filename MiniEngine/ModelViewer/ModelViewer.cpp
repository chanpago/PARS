//
// Copyright (c) Microsoft. All rights reserved.
// This code is licensed under the MIT License (MIT).
// THIS CODE IS PROVIDED *AS IS* WITHOUT WARRANTY OF
// ANY KIND, EITHER EXPRESS OR IMPLIED, INCLUDING ANY
// IMPLIED WARRANTIES OF FITNESS FOR A PARTICULAR
// PURPOSE, MERCHANTABILITY, OR NON-INFRINGEMENT.
//
// Developed by Minigraph
//
// Author:  James Stanard
//

#include "GameCore.h"
#include "EngineProfiling.h"
#include "CameraController.h"
#include "BufferManager.h"
#include "Camera.h"
#include "CommandContext.h"
#include "CommandListManager.h"
#include "TemporalEffects.h"
#include "MotionBlur.h"
#include "DepthOfField.h"
#include "PostEffects.h"
#include "SSAO.h"
#include "FXAA.h"
#include "SystemTime.h"
#include "TextRenderer.h"
#include "ParticleEffectManager.h"
#include "GameInput.h"
#include "SponzaRenderer.h"
#include "glTF.h"
#include "Renderer.h"
#include "Model.h"
#include "ModelLoader.h"
#include "GameFramework/Character.h"
#include "GameFramework/World.h"
#include "WorldRenderer.h"
#include "PreviewAnimInstance.h"
#include "ViewerLabels.h"
#include "SkeletalMeshViewer.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "ShadowCamera.h"
#include "Display.h"
#include "imgui.h"
#include "imgui_stdlib.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#if defined(_M_X64)
#include "PhysicsDemo.h"
#include "FootSoleDebug.h"
#include "RagdollImpactTest.h"
bool RunRagdollImpactValidation(RagdollImpactTest& test, PARS::World& world, PARS::Character& player,
    const std::wstring& path, const std::function<bool(PhysicsDemo::MapId)>& enterMap);
bool RunHorizontalBalanceValidation(RagdollImpactTest& test, PARS::World& world, PARS::Character& player,
    const std::wstring& path);
bool RunCharacterBodyImpactValidation(RagdollImpactTest& test, PARS::World& world, PARS::Character& player,
    const std::wstring& path, uint32_t scenario, uint32_t frames);
#include "RagdollComparisonRunner.h"
bool RunRagdollValidation(PARS::World& world, PARS::Character& character, const std::wstring& reportPath);
bool RunPATransitionValidation(PARS::World& world, PARS::Character& character, const std::wstring& reportPath);
bool RunCharacterWallValidation(PARS::World& world, PARS::Character& character, const std::wstring& reportPath);
bool RunAirborneFallValidation(PARS::World& world, PARS::Character& character, PARS::Character& dummy,
    const std::wstring& reportPath);
bool RunPelvisDriveValidation(PARS::World& world, PARS::Character& character, const std::wstring& reportPath,
    uint32_t profile, uint32_t clip);
bool RunRagdollComparisonValidation(RagdollComparisonRunner& runner, const PARS::PhysicsAsset& asset,
    PhysicsWorld& owner, const std::wstring& reportPath);
#endif

#define LEGACY_RENDERER

using namespace GameCore;
using namespace Math;
using namespace Graphics;
using namespace std;

using Renderer::MeshSorter;

namespace
{
    const wchar_t* const kPreviewFiles[] =
    {
        L"Characters/Mixamo/Converted/Idle/Idle.gltf",
        L"Characters/Mixamo/Converted/Walking/Walking.gltf",
        L"Characters/Mixamo/Converted/SlowRun/SlowRun.gltf"
    };
    const char* const kPreviewNames[] = {"Idle", "Walking", "Slow Run"};
    constexpr uint32_t kPreviewCount = 3;
    const char* const kWalkingDirections[] =
    {
        "F", "B", "FL", "FR", "BL", "BR", "LL", "LR", "RL", "RR"
    };

    std::shared_ptr<const Model> LoadAnimationModel(const std::wstring& path, bool forceRebuild,
        SkeletalMeshViewer::AnimationModels& models)
    {
        // 플레이어, 더미, 메시 뷰어가 같은 파일의 모델을 공유한다.
        std::shared_ptr<const Model>& model = models[path];
        if (!model)
        {
            model = Renderer::LoadModel(path, forceRebuild);
        }
        return model;
    }

    struct ShoulderReactionClips
    {
    public:
        std::array<const char*, 2> names;
        std::array<uint32_t, 2> indices{};
        PARS::MotionFrameUsage usage;
    };

#if defined(_M_X64)
    void DrawFootStates(const PARS::SkeletalMeshComponent& mesh)
    {
        const PARS::FootSupportSnapshot& sample = mesh.GetFootSupport().GetSnapshot();
        for (size_t side = 0; side < sample.feet.size(); ++side)
        {
            const PARS::FootContactSample& contact = sample.feet[side].contact;
            ImGui::Text(u8"%s: 접지 %s / 이동 명령 %s", side == 0 ? u8"왼발" : u8"오른발",
                contact.hasSample && contact.grounded ? "ON" : "OFF",
                sample.footstep.feet[side].IsInProgress() ? "ON" : "OFF");
        }
    }

    bool RegisterRagdollAnimations(PARS::SkeletalMeshComponent& mesh, const std::wstring& directory, bool forceRebuild,
        SkeletalMeshViewer::AnimationModels& models, const std::array<uint32_t, 4>& shoveClips,
        const std::array<ShoulderReactionClips, 2>& shoulderClips, std::string& error)
    {
        PARS::AnimInstance& animation = mesh.GetAnimInstance();
        const uint32_t fallback = static_cast<uint32_t>(animation.GetAnimationCount());
        if (!animation.AddAnimation("Falling Down", LoadAnimationModel(directory + L"FallingDown/FallingDown.gltf", forceRebuild, models)) ||
            !mesh.SetFallingAnimation(fallback))
        {
            error = u8"기본 낙상 클립 Falling Down을 등록하지 못했습니다.";
            return false;
        }
        const uint32_t standing = static_cast<uint32_t>(animation.GetAnimationCount());
        if (!animation.AddAnimation("Standing Up", LoadAnimationModel(directory + L"StandingUp/StandingUp.gltf", forceRebuild, models)) ||
            !mesh.SetStandingUpAnimation(standing, 0))
        {
            error = u8"기상 클립 Standing Up을 등록하지 못했습니다.";
            return false;
        }
        for (size_t direction = 0; direction < shoveClips.size(); ++direction)
        {
            if (!mesh.SetDirectionalFallingAnimation(static_cast<PARS::FallDirection>(direction), shoveClips[direction]))
            {
                error = u8"방향별 낙상 클립을 연결하지 못했습니다.";
                return false;
            }
        }
        const std::array<std::string, 3> flailNames =
        {
            "M_ragdoll_flail_legsFirst", "M_ragdoll_flail_armsFirst", "M_ragdoll_flail_armsDown"
        };
        std::array<uint32_t, 3> flailIndices;
        for (size_t slot = 0; slot < flailNames.size(); ++slot)
        {
            const std::string& name = flailNames[slot];
            const std::wstring path = directory + L"AirborneFlails/" + Utility::UTF8ToWideString(name) + L".gltf";
            flailIndices[slot] = static_cast<uint32_t>(animation.GetAnimationCount());
            if (!animation.AddAnimation(name, LoadAnimationModel(path, forceRebuild, models)))
            {
                error = std::string(u8"공중 낙하 클립을 불러오지 못했습니다. ") + name;
                return false;
            }
        }
        // 공중 낙하 자동 전환은 잠시 절벽 검증에서만 사용한다.
        std::wstring airborneFallReport;
        if (CommandLineArgs::GetString(L"airbornefalltest", airborneFallReport) &&
            !mesh.SetAirborneFallAnimations(flailIndices))
        {
            error = u8"공중 낙하 클립 세 개를 등록하지 못했습니다.";
            return false;
        }
        for (const ShoulderReactionClips& pair : shoulderClips)
        {
            if (!mesh.SetShoveReactionAnimations(pair.indices[0], pair.indices[1], pair.usage))
            {
                error = u8"좌우 어깨 밀침 반응 클립을 등록하지 못했습니다.";
                return false;
            }
        }
        return true;
    }
#endif

    void LoadViewerAnimations(const std::wstring& directory, bool forceRebuild, SkeletalMeshViewer::AnimationModels& models)
    {
        WIN32_FIND_DATAW entry{};
        const HANDLE search = FindFirstFileW((directory + L"*").c_str(), &entry);
        if (search == INVALID_HANDLE_VALUE)
        {
            return;
        }
        do
        {
            const std::wstring name = entry.cFileName;
            if (name == L"." || name == L".." || (entry.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT))
            {
                continue;
            }
            const std::wstring path = directory + name;
            if (entry.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)
            {
                LoadViewerAnimations(path + L"/", forceRebuild, models);
                continue;
            }
            const std::wstring extension = Utility::ToLower(Utility::GetFileExtension(name));
            if (extension == L"gltf" || extension == L"glb")
            {
                LoadAnimationModel(path, forceRebuild, models);
            }
        }
        while (FindNextFileW(search, &entry));
        FindClose(search);
    }

    // 실행 파일 위치와 작업 디렉터리 양쪽을 기준으로 프로젝트 에셋을 찾는다.
    // 빌드 출력 폴더에서 직접 실행한 경우에도 동작한다.
    template<size_t FileCount>
    std::wstring FindAssetRoot(const wchar_t* const (&requiredFiles)[FileCount])
    {
        wchar_t path[32768];
        for (int location = 0; location < 2; ++location)
        {
            DWORD length = location == 0 ? GetModuleFileNameW(nullptr, path, _countof(path))
                                         : GetCurrentDirectoryW(_countof(path), path);
            if (length == 0 || length >= _countof(path))
            {
                continue;
            }
            std::wstring directory(path, length);
            if (location == 0)
            {
                directory = directory.substr(0, directory.find_last_of(L"/\\"));
            }
            while (!directory.empty())
            {
                const std::wstring root = directory + L"/Assets/";
                bool found = true;
                for (const wchar_t* file : requiredFiles)
                {
                    const DWORD attributes = GetFileAttributesW((root + file).c_str());
                    found &= attributes != INVALID_FILE_ATTRIBUTES && !(attributes & FILE_ATTRIBUTE_DIRECTORY);
                }
                if (found)
                {
                    return root;
                }
                const size_t separator = directory.find_last_of(L"/\\");
                if (separator == std::wstring::npos)
                {
                    break;
                }
                directory.resize(separator);
            }
        }
        return L"";
    }

#if defined(_M_X64)
    constexpr ImGuiKey kMapDebugShortcut = ImGuiKey_F2;

    void DrawMapShortcut(const char* key, const char* action)
    {
        ImGui::TextColored(ImVec4(.45f, .75f, .9f, 1.0f), "%s", key);
        ImGui::SameLine(ImGui::GetStyle().WindowPadding.x + ImGui::CalcTextSize(u8"우클릭 유지").x + ImGui::GetStyle().ItemSpacing.x);
        ImGui::TextUnformatted(action);
    }

    bool IsAutomatedViewerRun()
    {
        const wchar_t* const reportOptions[] =
        {
            L"horizontalbalancetest", L"bodyimpacttest", L"impacttest", L"pelvistest", L"patransitiontest", L"pawalltest",
            L"ragdolltest", L"airbornefalltest", L"comparisontest", L"comparisonreturncapture", L"comparisoncapture", L"impactcapture"
        };
        std::wstring path;
        for (const wchar_t* option : reportOptions)
        {
            if (CommandLineArgs::GetString(option, path))
            {
                return true;
            }
        }
        uint32_t preview = 0;
        return CommandLineArgs::GetInteger(L"comparisonpreview", preview) && preview != 0;
    }
#endif
}

class ModelViewer : public GameCore::IGameApp
{
public:
    ModelViewer(void)
    {
#if defined(_M_X64)
        m_PlayerFootSoles.SetVisible(false);
#endif
    }

public:
    virtual void Startup(void) override;
    virtual void Cleanup(void) override;

    virtual void Update(float deltaT) override;
    virtual void RenderScene(void) override;
    virtual void RenderUI(GraphicsContext&) override;
    virtual bool IsDone() override
    {
        if (m_RagdollTestDone)
        {
            return true;
        }
#if defined(_M_X64)
        std::wstring impactCapture;
        if (CommandLineArgs::GetString(L"impactcapture", impactCapture) && ++m_ImpactCaptureFrames == 12)
        {
            g_OverlayBuffer.ExportToFile(impactCapture + L".ui");
            g_SceneColorBuffer.ExportToFile(impactCapture + L".scene");
            return true;
        }
        std::wstring comparisonCapture;
        const bool captureReturn = CommandLineArgs::GetString(L"comparisonreturncapture", comparisonCapture);
        if (m_Comparison && (captureReturn || CommandLineArgs::GetString(L"comparisoncapture", comparisonCapture)))
        {
            // Read back the rendered buffers; PrintWindow cannot capture a DX12 flip-model window.
            if (++m_ComparisonCaptureFrames == 10)
            {
                g_OverlayBuffer.ExportToFile(comparisonCapture + L".launch.ui");
            }
            const bool returned = captureReturn && !m_Comparison->IsShowingScene() && !m_WasComparing &&
                !m_Comparison->GetResults().GetFrames().empty();
            if (returned || (!captureReturn && m_Comparison->GetState() == RagdollComparisonRunner::State::Complete))
            {
                g_OverlayBuffer.ExportToFile(comparisonCapture + L".ui");
                g_SceneColorBuffer.ExportToFile(comparisonCapture + L".scene");
                if (captureReturn)
                {
                    const PARS::PlayerController* player = GetPlayerController();
                    const bool controlsRestored = player && player->IsInputEnabled() && !m_FreeCamera &&
                        !(m_MeshViewer && m_MeshViewer->WantsInput());
                    const bool springArmApplied = m_SpringArm && &m_SpringArm->GetOwner() == GetPreviewCharacter() &&
                        float(Length(m_Camera.GetPosition() - m_SpringArm->GetCameraLocation())) < 1e-4f;
                    std::ofstream report(comparisonCapture + L".txt");
                    report << (controlsRestored && springArmApplied ? "PASS" : "FAIL") << ": returned to the player scene with movement input and spring arm camera\n"
                           << "samples=" << m_Comparison->GetResults().GetFrames().size() << '\n'
                           << "spring_arm_m=" << (m_SpringArm ? m_SpringArm->GetCurrentArmLength() : -1) << '\n';
                }
                return true;
            }
        }
#endif
        if (!ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            return false;
        }
        if (m_ViewportMouseCaptured)
        {
            ReleaseViewportMouse();
            return false;
        }
        // 미리보기에 포커스가 있으면 Escape를 미리보기에서 처리한다(기즈모 드래그 취소).
        return !ImGui::GetIO().WantCaptureKeyboard && !(m_MeshViewer && m_MeshViewer->WantsInput());
    }

private:
    void LoadAnimationPreview(bool forceRebuild);
    void SelectPreview(uint32_t index);
    void ResetPreviewCamera();
    void UpdateCharacterInput(float deltaTime, bool mouseLook);
    void UpdateFollowCamera(float deltaTime = 0);
    void UpdateSceneViewport();
    bool UpdateViewportMouse();
    void ReleaseViewportMouse();
    void SetFreeCamera(bool freeCamera);
    void RenderModels(Renderer::MeshSorter& sorter);
    void DrawSettingsPanel();
    void DrawCharacterAnimationTab();
    void DrawRagdollPanel(PARS::Character& character);
    void EnableActiveRagdoll(PARS::Character& character);
    void ApplyPendingPhysicsAssetSave();
#if defined(_M_X64)
    bool EnterMap(PhysicsDemo::MapId map);
    void DrawMapSelection();
    void DrawMapOverlays();
    bool ResetMapCharacter(bool resetAnimation = false);
    void LoadFootDebugDisplaySettings(const std::wstring& path);
    bool SaveFootDebugDisplaySettings();
#endif

public:
    virtual bool UsesImGui() const override
    {
        return true;
    }
#if defined(_M_X64)
    bool IsEngineOverlayVisible() const override
    {
        return m_MapDebugVisible && (!m_ShowLandingPlanOnly || m_MapSelectionVisible || (m_Comparison && m_Comparison->IsShowingScene()));
    }
#endif

private:
    void SetPlayerFootDebugVisible(bool visible);
#if defined(_M_X64)
    FootDebugDisplaySettings GetFootDebugDisplaySettings() const;
    bool IsLandingPlanOnlyViewActive() const
    {
        return m_MapDebugVisible && m_ShowLandingPlanOnly;
    }
#endif
    bool HasSettingsPanel() const;
    PARS::PlayerController* GetPlayerController() const
    {
        return m_World.FindActor<PARS::PlayerController>(m_PlayerController);
    }
    PARS::Character* GetPreviewCharacter() const
    {
        return m_World.FindActor<PARS::Character>(m_PreviewCharacter);
    }
    PreviewAnimInstance* GetPreviewAnimation() const;

private:
    Camera m_Camera;
    ModelInstance m_ModelInst;
    ShadowCamera m_SunShadowCamera;
    unique_ptr<CameraController> m_CameraController;
    PARS::World m_World;
    PARS::ActorHandle m_PreviewCharacter; // 참조만 보관하며, Actor의 소유자는 World다.
    PARS::ActorHandle m_PlayerController;
    PARS::SpringArmComponent* m_SpringArm = nullptr; // 캐릭터 Actor가 소유한다.
    std::string m_PreviewError;
    std::string m_RagdollMessage;
    std::string m_CharacterPAPath = "Mixamo.physics.json";
    std::string m_DefaultPAPath;
    std::unique_ptr<PARS::PhysicsAsset> m_PendingSavedPA;
    std::string m_PendingPASavePath;
    unique_ptr<SkeletalMeshViewer> m_MeshViewer;
#if defined(_M_X64)
    unique_ptr<PhysicsDemo> m_PhysicsDemo;
    // 더미 전용 표시 객체는 이를 참조하는 충격 테스트보다 먼저 생성한다.
    FootSoleDebug m_PlayerFootSoles;
    FootSoleDebug m_DummyFootSoles;
    unique_ptr<RagdollImpactTest> m_ImpactTest;
    unique_ptr<RagdollComparisonRunner> m_Comparison;
    std::string m_MapError;
    std::wstring m_FootDebugSettingsPath;
    std::string m_FootDebugSettingsMessage;
#endif
    D3D12_VIEWPORT m_MainViewport{};
    D3D12_RECT m_MainScissor{};
    ImVec2 m_SceneOrigin{};
    ImVec2 m_SceneSize{};
    float m_SettingsPanelWidth = 460.0f;
    float m_ControlYaw = XM_PI;
    float m_ControlPitch = 0.28f;
#if defined(_M_X64)
    uint32_t m_ImpactCaptureFrames = 0;
    uint32_t m_ComparisonCaptureFrames = 0;
#endif
    bool m_FreeCamera = false;
    bool m_SettingsPanelVisible = true;
    bool m_ViewportMouseCaptured = false;
    bool m_IsAiming = false;
    bool m_PreviewMode = false;
    bool m_PreviewReady = false;
    bool m_ActiveSupport = true;
    bool m_PlayerFootDebugVisible = false;
    bool m_RagdollTestDone = false;
    bool m_SponzaStarted = false;
#if defined(_M_X64)
    FootDebugDisplaySettings m_FootDebugSettings;
    bool m_ContactOverlayVisible = false;
    bool m_MapDebugVisible = true;
    bool m_ShowLandingPlanOnly = false;
    bool m_WasComparing = false;
    bool m_PreComparisonFreeCamera = false;
    bool m_MapSelectionVisible = false;
    bool m_ForceMapRebuild = false;
    PhysicsDemo::MapId m_PendingMap = PhysicsDemo::MapId::Count;
#endif
};

CREATE_APPLICATION(ModelViewer)

ExpVar g_SunLightIntensity("Viewer/Lighting/Sun Light Intensity", 4.0f, 0.0f, 16.0f, 0.1f);
// 맵을 비추는 (0.4, 1, 0.6) 방향과 같은 방위각과 고도에서 시작한다.
NumVar g_SunOrientation("Viewer/Lighting/Sun Orientation", 0.982794f, -100.0f, 100.0f, 0.1f);
NumVar g_SunInclination("Viewer/Lighting/Sun Inclination", 0.602269f, 0.0f, 1.0f, 0.01f);

void ChangeIBLSet(EngineVar::ActionType);
void ChangeIBLBias(EngineVar::ActionType);

DynamicEnumVar g_IBLSet("Viewer/Lighting/Environment", ChangeIBLSet);
std::vector<std::pair<TextureRef, TextureRef>> g_IBLTextures;
NumVar g_IBLBias("Viewer/Lighting/Gloss Reduction", 2.0f, 0.0f, 10.0f, 1.0f, ChangeIBLBias);

void ChangeIBLSet(EngineVar::ActionType)
{
    int setIdx = g_IBLSet - 1;
    if (setIdx < 0)
    {
        Renderer::SetIBLTextures(nullptr, nullptr);
    }
    else
    {
        auto texturePair = g_IBLTextures[setIdx];
        Renderer::SetIBLTextures(texturePair.first, texturePair.second);
    }
}

void ChangeIBLBias(EngineVar::ActionType)
{
    Renderer::SetIBLBias(g_IBLBias);
}

void LoadIBLTextures()
{
    Utility::Printf("Loading IBL environment maps\n");

    std::wstring directory = L"Textures/";
    const wchar_t* pattern = L"*_diffuseIBL.dds";
    WIN32_FIND_DATA ffd;
    HANDLE hFind = FindFirstFileW((directory + pattern).c_str(), &ffd);
    if (hFind == INVALID_HANDLE_VALUE)
    {
        wchar_t executable[32768];
        const DWORD length = GetModuleFileNameW(nullptr, executable, _countof(executable));
        if (length > 0 && length < _countof(executable))
        {
            directory = Utility::GetBasePath(std::wstring(executable, length)) + L"Textures/";
            hFind = FindFirstFileW((directory + pattern).c_str(), &ffd);
        }
    }

    g_IBLSet.AddEnum(L"None");

    if (hFind != INVALID_HANDLE_VALUE)
    {
        do
        {
            if (ffd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)
            {
                continue;
            }

            std::wstring diffuseFile = ffd.cFileName;
            std::wstring baseFile = diffuseFile;
            baseFile.resize(baseFile.rfind(L"_diffuseIBL.dds"));
            std::wstring specularFile = baseFile + L"_specularIBL.dds";

            TextureRef diffuseTex = TextureManager::LoadDDSFromFile(directory + diffuseFile);
            if (diffuseTex.IsValid())
            {
                TextureRef specularTex = TextureManager::LoadDDSFromFile(directory + specularFile);
                if (specularTex.IsValid())
                {
                    g_IBLSet.AddEnum(baseFile);
                    g_IBLTextures.push_back(std::make_pair(diffuseTex, specularTex));
                }
            }
        }
        while (FindNextFileW(hFind, &ffd) != 0);
        FindClose(hFind);
    }

    Utility::Printf("Found %u IBL environment map sets\n", g_IBLTextures.size());

    if (g_IBLTextures.size() > 0)
    {
        g_IBLSet.Increment();
    }
}

void ModelViewer::Startup(void)
{
    MotionBlur::Enable = true;
    TemporalEffects::EnableTAA = true;
    FXAA::Enable = false;
    PostEffects::EnableHDR = true;
    PostEffects::EnableAdaptation = true;
    SSAO::Enable = true;

    Renderer::Initialize();
    m_World.BeginPlay();

    // 일반 실행은 맵 선택 화면에서 시작하고, 자동 검증은 기존 테스트장으로 진입한다.
    // -physics 0은 Sponza를 선택하며, -model은 기존처럼 단일 모델을 선택한다.
    uint32_t physicsMode = 1;
    const bool hasPhysicsOption = CommandLineArgs::GetInteger(L"physics", physicsMode);
    std::wstring gltfFileName;
    const bool hasModel = CommandLineArgs::GetString(L"model", gltfFileName);
    bool forceRebuild = false;
    uint32_t rebuildValue;
    if (CommandLineArgs::GetInteger(L"rebuild", rebuildValue))
    {
        forceRebuild = rebuildValue != 0;
    }
#if defined(_M_X64)
    if (physicsMode && !hasModel && !IsAutomatedViewerRun())
    {
        m_MapSelectionVisible = true;
        m_ForceMapRebuild = forceRebuild;
        MotionBlur::Enable = false;
        TemporalEffects::EnableTAA = false;
        PostEffects::EnableAdaptation = false;
        SSAO::Enable = false;
        return;
    }
    if (physicsMode && !hasModel)
    {
        if (m_World.InitializePhysics())
        {
            m_PhysicsDemo.reset(new PhysicsDemo(m_World));
        }
        if (m_PhysicsDemo && m_PhysicsDemo->Startup())
        {
            MotionBlur::Enable = false;
            TemporalEffects::EnableTAA = false; // 이 단순 렌더링 패스에는 객체 속도 버퍼가 없다.
            PostEffects::EnableAdaptation = false;
            SSAO::Enable = false;
            LoadIBLTextures();

            // [Startup의 캐릭터 초기화 진입점]
            // 이 함수 안에서 모델·애니메이션·PA를 설정한 뒤 m_World.InitializePendingActors()를 호출한다.
            // 새 Actor와 컴포넌트의 BeginPlay로 물리 객체를 생성하고, 첫 포즈의 렌더 데이터까지 준비한다.
            std::wstring ragdollReport;
            const bool checkAirborneFall = CommandLineArgs::GetString(L"airbornefalltest", ragdollReport);
            if (checkAirborneFall)
            {
                m_PhysicsDemo->LoadMap(PhysicsDemo::MapId::Cliff);
            }
            LoadAnimationPreview(forceRebuild);
            if (checkAirborneFall)
            {
                if (GetPreviewCharacter() && m_ImpactTest && m_ImpactTest->GetDummy())
                {
                    RunAirborneFallValidation(m_World, *GetPreviewCharacter(), *m_ImpactTest->GetDummy(), ragdollReport);
                }
                m_RagdollTestDone = true;
            }
            else if (CommandLineArgs::GetString(L"bodyimpacttest", ragdollReport))
            {
                if (m_MeshViewer)
                {
                    m_MeshViewer->Close();
                }
                uint32_t scenario = 0;
                uint32_t frames = 720;
                CommandLineArgs::GetInteger(L"bodyimpactcase", scenario);
                CommandLineArgs::GetInteger(L"bodyimpactframes", frames);
                if (m_ImpactTest && GetPreviewCharacter())
                {
                    RunCharacterBodyImpactValidation(*m_ImpactTest, m_World, *GetPreviewCharacter(), ragdollReport, scenario, frames);
                }
                std::wstring capture;
                m_RagdollTestDone = !CommandLineArgs::GetString(L"impactcapture", capture);
                if (!m_RagdollTestDone && m_ImpactTest && m_ImpactTest->GetDummy())
                {
                    // 검증 종료 뒤의 정지 화면은 멀어진 플레이어 대신 충격을 받은 더미를 비춘다.
                    const Vector3 target = m_ImpactTest->GetDummy()->GetMesh().GetRagdoll().GetPosition();
                    m_Camera.SetEyeAtUp(target + Vector3(3, 2, 4), target, Vector3(kYUnitVector));
                    SetFreeCamera(true);
                    m_Camera.Update();
                }
            }
            else if (CommandLineArgs::GetString(L"horizontalbalancetest", ragdollReport))
            {
                if (m_ImpactTest && GetPreviewCharacter())
                {
                    RunHorizontalBalanceValidation(*m_ImpactTest, m_World, *GetPreviewCharacter(), ragdollReport);
                }
                m_RagdollTestDone = true;
            }
            else if (CommandLineArgs::GetString(L"impacttest", ragdollReport))
            {
                if (m_MeshViewer)
                {
                    m_MeshViewer->Close();
                }
                if (m_ImpactTest && GetPreviewCharacter())
                {
                    RunRagdollImpactValidation(*m_ImpactTest, m_World, *GetPreviewCharacter(), ragdollReport,
                        [this](PhysicsDemo::MapId map) -> bool
                        {
                            return EnterMap(map);
                        });
                }
                std::wstring capture;
                m_RagdollTestDone = !CommandLineArgs::GetString(L"impactcapture", capture);
            }
            else if (CommandLineArgs::GetString(L"pelvistest", ragdollReport))
            {
                uint32_t profile = 2;
                uint32_t clip = 0;
                CommandLineArgs::GetInteger(L"turnprofile", profile);
                CommandLineArgs::GetInteger(L"testclip", clip);
                if (PARS::Character* character = GetPreviewCharacter())
                {
                    RunPelvisDriveValidation(m_World, *character, ragdollReport, profile, clip);
                }
                m_RagdollTestDone = true;
            }
            else if (CommandLineArgs::GetString(L"patransitiontest", ragdollReport))
            {
                if (PARS::Character* character = GetPreviewCharacter())
                {
                    RunPATransitionValidation(m_World, *character, ragdollReport);
                }
                m_RagdollTestDone = true;
            }
            else if (CommandLineArgs::GetString(L"pawalltest", ragdollReport))
            {
                if (PARS::Character* character = GetPreviewCharacter())
                {
                    RunCharacterWallValidation(m_World, *character, ragdollReport);
                }
                m_RagdollTestDone = true;
            }
            else if (CommandLineArgs::GetString(L"ragdolltest", ragdollReport))
            {
                if (PARS::Character* character = GetPreviewCharacter())
                {
                    RunRagdollValidation(m_World, *character, ragdollReport);
                }
                m_RagdollTestDone = true;
            }
            return;
        }
        Utility::Printf("Physics demo initialization failed; loading the model viewer.\n");
        m_PhysicsDemo.reset();
    }
#endif

    LoadIBLTextures();

    if (!hasModel && !hasPhysicsOption)
    {
        // [Startup의 캐릭터 초기화 진입점] 위 물리 데모 경로를 사용하지 않을 때의 프리뷰 초기화다.
        // 이 함수 내부의 m_World.InitializePendingActors()에서 새 Actor와 컴포넌트의 BeginPlay를 실행한다.
        LoadAnimationPreview(forceRebuild);
        return;
    }

    if (!hasModel)
    {
#ifdef LEGACY_RENDERER
        Sponza::Startup(m_Camera);
        m_SponzaStarted = true;
#else
        m_ModelInst = Renderer::LoadModel(L"Sponza/PBR/sponza2.gltf", forceRebuild);
        m_ModelInst.Resize(100.0f * m_ModelInst.GetRadius());
        OrientedBox obb = m_ModelInst.GetBoundingBox();
        float modelRadius = Length(obb.GetDimensions()) * 0.5f;
        const Vector3 eye = obb.GetCenter() + Vector3(modelRadius * 0.5f, 0.0f, 0.0f);
        m_Camera.SetEyeAtUp(eye, Vector3(kZero), Vector3(kYUnitVector));
#endif
    }
    else
    {
        m_ModelInst = Renderer::LoadModel(gltfFileName, forceRebuild);
        m_ModelInst.LoopAllAnimations();
        m_ModelInst.Resize(10.0f);

        MotionBlur::Enable = false;
        // 스키닝 메시는 아직 시간적 재투영에 사용할 객체 속도를 기록하지 않는다.
        if (m_ModelInst.GetNumAnimations() > 0)
        {
            TemporalEffects::EnableTAA = false;
            FXAA::Enable = true;
        }
    }

    m_Camera.SetZRange(1.0f, 10000.0f);
    if (gltfFileName.size() == 0)
    {
        m_CameraController.reset(new FlyingFPSCamera(m_Camera, Vector3(kYUnitVector)));
    }
    else
    {
        m_CameraController.reset(new OrbitCamera(m_Camera, m_ModelInst.GetBoundingSphere(), Vector3(kYUnitVector)));
    }
}

#if defined(_M_X64)
bool ModelViewer::EnterMap(PhysicsDemo::MapId map)
{
    // UI 콜백 밖에서 이전 프레임의 렌더 참조를 끝낸 뒤 지형을 교체한다.
    g_CommandManager.IdleGPU();
    m_MapError.clear();
    std::wstring sceneryPath;
    if (map == PhysicsDemo::MapId::Gatehouse)
    {
        const wchar_t* const files[] = {L"Maps/Gatehouse/Courtyard.gltf"};
        const std::wstring root = FindAssetRoot(files);
        if (root.empty())
        {
            m_MapError = u8"왕관 성문 광장의 Courtyard.gltf를 찾을 수 없습니다.";
            return false;
        }
        sceneryPath = root + files[0];
    }
    if (!m_PhysicsDemo)
    {
        if (!m_World.InitializePhysics())
        {
            m_MapError = u8"물리 월드를 초기화하지 못했습니다. 다시 선택해 주세요.";
            return false;
        }
        m_PhysicsDemo = std::make_unique<PhysicsDemo>(m_World);
        if (!m_PhysicsDemo->Startup(map, sceneryPath))
        {
            m_PhysicsDemo->Cleanup();
            m_PhysicsDemo.reset();
            m_MapError = u8"맵을 생성하지 못했습니다. 다시 선택해 주세요.";
            return false;
        }
        LoadIBLTextures();
        m_World.BeginPlay();
        LoadAnimationPreview(m_ForceMapRebuild);
        if (!m_PreviewReady)
        {
            m_MapError = m_PreviewError.empty() ? u8"캐릭터를 불러오지 못했습니다." : m_PreviewError;
            m_MeshViewer.reset();
            m_Comparison.reset();
            m_ImpactTest.reset();
            m_PreviewCharacter = {};
            m_PlayerController = {};
            m_SpringArm = nullptr;
            m_World.Clear();
            m_PhysicsDemo->Cleanup();
            m_PhysicsDemo.reset();
            m_PreviewMode = false;
            return false;
        }
    }
    else
    {
        PARS::Character* character = GetPreviewCharacter();
        if (!character || !character->StopRagdoll(m_RagdollMessage))
        {
            m_MapError = u8"캐릭터 상태를 초기화하지 못했습니다. " + m_RagdollMessage;
            return false;
        }
        if (!m_PhysicsDemo->LoadMap(map, sceneryPath))
        {
            m_MapError = u8"새 맵을 생성하지 못했습니다. 기존 맵을 유지합니다.";
            return false;
        }
        if (m_Comparison)
        {
            m_Comparison->ReturnToPlayer();
            m_Comparison->Reset();
        }
        m_WasComparing = false;
        if (m_ImpactTest)
        {
            const bool dummiesReady = m_ImpactTest->ConfigureMap(*m_PhysicsDemo);
            // 이전 프레임의 GPU 사용이 끝났으므로 떠난 더미의 충돌체도 첫 물리 스텝 전에 회수한다.
            m_World.CollectGarbage();
            if (!dummiesReady)
            {
                m_MapError = m_ImpactTest->GetStatusMessage();
                return false;
            }
        }
        if (!ResetMapCharacter(true))
        {
            m_MapError = m_RagdollMessage;
            return false;
        }
    }
    if (m_MeshViewer)
    {
        m_MeshViewer->Close();
    }
    m_ControlYaw = XM_PI;
    m_ControlPitch = .28f;
    SetFreeCamera(false);
    m_World.SetPhysicsPaused(false);
    m_World.SetPhysicsTimeScale(1.0f);
    ResetPreviewCamera();
    m_MapSelectionVisible = false;
    Utility::Printf("Map selected: %u\n", static_cast<uint32_t>(map));
    return true;
}

bool ModelViewer::ResetMapCharacter(bool resetAnimation)
{
    PARS::Character* character = GetPreviewCharacter();
    if (!character || !m_PhysicsDemo || !character->StopRagdoll(m_RagdollMessage))
    {
        return false;
    }
    const float halfHeight = character->GetCapsuleComponent().GetHalfHeight();
    character->SetActorTransform(m_PhysicsDemo->GetPlayerSpawn(character->GetActorTransform(), halfHeight));
    character->GetCharacterMovement().StopMovementImmediately();
    if (resetAnimation)
    {
        if (PreviewAnimInstance* animation = GetPreviewAnimation())
        {
            animation->SetLocomotionEnabled(true);
            animation->PlayAnimation(0);
        }
    }
    if (m_SpringArm)
    {
        m_SpringArm->ResetLagState();
    }
    return true;
}

void ModelViewer::DrawMapSelection()
{
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->Pos);
    ImGui::SetNextWindowSize(viewport->Size);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(.055f, .075f, .11f, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(28, 28));
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_NoDocking;
    if (ImGui::Begin("PARS Map Selection", nullptr, flags))
    {
        const float width = (std::min)(960.0f, ImGui::GetContentRegionAvail().x);
        const float left = (std::max)(28.0f, (viewport->Size.x - width) * .5f);
        ImGui::SetCursorPosX(left);
        ImGui::BeginGroup();
        ImGui::TextColored(ImVec4(.45f, .75f, .9f, 1), "PARS / PHYSICS PLAYGROUND");
        ImGui::Dummy(ImVec2(0, 12));
        ImGui::TextUnformatted(u8"어디에서 시작할까요?");
        ImGui::TextDisabled(u8"맵을 클릭하면 입장합니다. 입장 후에도 상단 '맵' 메뉴에서 다시 선택할 수 있습니다.");
        ImGui::Dummy(ImVec2(0, 22));
        const int columns = width >= 640.0f ? 2 : 1;
        if (ImGui::BeginTable("Map choices", columns, ImGuiTableFlags_SizingStretchSame, ImVec2(width, 0)))
        {
            struct MapChoice
            {
            public:
                ImU32 accent;
                PhysicsDemo::MapId map;
            };
            static constexpr MapChoice mapChoices[] =
            {
                { IM_COL32(103, 174, 211, 255), PhysicsDemo::MapId::TestYard },
                { IM_COL32(224, 145, 110, 255), PhysicsDemo::MapId::Cliff },
                { IM_COL32(218, 183, 121, 255), PhysicsDemo::MapId::Gatehouse }
            };
            for (const MapChoice& choice : mapChoices)
            {
                ImGui::TableNextColumn();
                ImGui::PushID(static_cast<int>(choice.map));
                const ImVec2 start = ImGui::GetCursorScreenPos();
                const ImVec2 size(ImGui::GetContentRegionAvail().x, 166);
                ImGui::BeginDisabled(m_PendingMap != PhysicsDemo::MapId::Count);
                if (ImGui::InvisibleButton("Enter map", size))
                {
                    m_MapError.clear();
                    m_PendingMap = choice.map;
                }
                const bool hovered = ImGui::IsItemHovered();
                ImDrawList* draw = ImGui::GetWindowDrawList();
                draw->AddRectFilled(start, ImVec2(start.x + size.x, start.y + size.y),
                    hovered ? IM_COL32(38, 57, 78, 255) : IM_COL32(25, 37, 53, 255), 10);
                draw->AddRect(start, ImVec2(start.x + size.x, start.y + size.y),
                    hovered ? choice.accent : IM_COL32(49, 65, 85, 255), 10);
                draw->AddRectFilled(ImVec2(start.x + 18, start.y + 21),
                    ImVec2(start.x + 22, start.y + 42), choice.accent, 2);
                draw->AddText(ImVec2(start.x + 34, start.y + 22), IM_COL32(237, 243, 250, 255),
                    PhysicsDemo::GetMapName(choice.map));
                draw->AddText(nullptr, 0, ImVec2(start.x + 20, start.y + 62), IM_COL32(173, 190, 210, 255),
                    PhysicsDemo::GetMapDescription(choice.map), nullptr, size.x - 40);
                draw->AddText(ImVec2(start.x + 20, start.y + 132), choice.accent, u8"클릭하여 입장  >");
                if (hovered)
                {
                    ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                }
                ImGui::EndDisabled();
                ImGui::Dummy(ImVec2(0, 12));
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        ImGui::Dummy(ImVec2(0, 14));
        if (m_PendingMap != PhysicsDemo::MapId::Count)
        {
            ImGui::Text(u8"%s 불러오는 중...", PhysicsDemo::GetMapName(m_PendingMap));
        }
        else if (!m_MapError.empty())
        {
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
            ImGui::TextColored(ImVec4(1, .55f, .45f, 1), "%s", m_MapError.c_str());
            ImGui::PopTextWrapPos();
        }
        if (m_PhysicsDemo && m_PreviewReady)
        {
            ImGui::TextDisabled(u8"새 맵에 입장하면 캐릭터, 더미와 발사체가 초기화됩니다.");
            if (ImGui::Button(u8"현재 맵으로 돌아가기", ImVec2(240, 36)))
            {
                m_MapSelectionVisible = false;
                m_MapError.clear();
            }
        }
        ImGui::EndGroup();
    }
    ImGui::End();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
}
#endif

void ModelViewer::LoadAnimationPreview(bool forceRebuild)
{
    m_PreviewMode = true;
    MotionBlur::Enable = false;
    TemporalEffects::EnableTAA = false;
    FXAA::Enable = true;
    ResetPreviewCamera();

    const std::wstring assetRoot = FindAssetRoot(kPreviewFiles);
    if (assetRoot.empty())
    {
        m_PreviewError = u8"Assets/Characters/Mixamo/Converted에서 대기, 걷기, 달리기 애니메이션을 찾을 수 없습니다.";
        return;
    }
    const std::wstring characterDirectory = assetRoot + L"Characters/";
    const std::wstring root = characterDirectory + L"Mixamo/";

    /*
    idle,walk,run에 사용할 모델 데이터를 파일에서 읽어 models배열에 저장한다.
    가져오는 데이터는 다음과 같다.
    - 외형 정보: 메시, 재질, 텍스처
    - 본 정보: 본 목록과 계층, 스키닝 연결 정보, 역바인드 행렬
    - 애니메이션 정보: 시간에 따른 본의 위치·회전·크기 변화

    완료되면
    models[0] → Idle 모델 데이터
    models[1] → Walking 모델 데이터
    models[2] → SlowRun 모델 데이터
    이렇게 저장됨
    */
    const std::wstring convertedDirectory = root + L"Converted/";
    SkeletalMeshViewer::AnimationModels animationModels;
    std::shared_ptr<const Model> models[kPreviewCount];
    for (uint32_t i = 0; i < kPreviewCount; ++i)
    {
        std::shared_ptr<const Model>& model = models[i];
        model = LoadAnimationModel(assetRoot + kPreviewFiles[i], forceRebuild, animationModels);
        if (!model || model->m_NumAnimations == 0 || model->m_Animations[0].duration <= 0.0f)
        {
            m_PreviewError = std::string(u8"애니메이션을 불러오지 못했습니다: ") + kPreviewNames[i];
            return;
        }
    }

    const std::shared_ptr<const Model> playerMesh = Renderer::LoadModel(characterDirectory + L"Gameplay/Paladin J Nordstrom.gltf", forceRebuild);
    if (!playerMesh)
    {
        m_PreviewError = u8"플레이어 메시 Paladin J Nordstrom을 불러오지 못했습니다.";
        return;
    }
    PARS::Character* character = m_World.SpawnActor<PARS::Character>("Paladin J Nordstrom");
    if (!character)
    {
        return;
    }
    PARS::SkeletalMeshComponent& mesh = character->GetMesh();
    if (!mesh.SetSkeletalMesh(playerMesh) || !mesh.SetAnimInstance(std::make_unique<PreviewAnimInstance>(mesh, kPreviewCount)))
    {
        m_PreviewError = u8"팔라딘의 스켈레탈 메시를 초기화하지 못했습니다.";
        character->Destroy();
        return;
    }
    // 팔라딘의 외형에 공용 스켈레톤의 대기, 걷기, 달리기 클립을 등록한다.
    for (uint32_t i = 0; i < kPreviewCount; ++i)
    {
        if (!mesh.GetAnimInstance().AddAnimation(kPreviewNames[i], models[i]))
        {
            m_PreviewError = std::string(u8"애니메이션과 캐릭터의 스켈레톤이 다릅니다: ") + kPreviewNames[i];
            character->Destroy();
            return;
        }
    }
    PARS::AnimInstance& motionSource = mesh.GetAnimInstance();
    std::vector<PARS::MotionClipSelection> motionClips{{0, PARS::MotionFrameUsage::Idle}};
    for (const char* direction : kWalkingDirections)
    {
        const uint32_t index = static_cast<uint32_t>(motionSource.GetAnimationCount());
        const std::string name = std::string("M_Neutral_Walk_Loop_") + direction;
        const std::wstring path = convertedDirectory + L"WalkingLoops/" + Utility::UTF8ToWideString(name) + L".gltf";
        const std::shared_ptr<const Model> model = LoadAnimationModel(path, forceRebuild, animationModels);
        if (!motionSource.AddAnimation(name, model))
        {
            m_PreviewError = std::string(u8"보행 클립을 등록하지 못했습니다. ") + name;
            character->Destroy();
            return;
        }
        motionClips.push_back({index, PARS::MotionFrameUsage::Walking});
    }
    const uint32_t backwardJog = static_cast<uint32_t>(motionSource.GetAnimationCount());
    const std::wstring backwardJogPath = convertedDirectory + L"SlowJogBackwards/SlowJogBackwards.gltf";
    if (!motionSource.AddAnimation("Slow Jog Backwards", LoadAnimationModel(backwardJogPath, forceRebuild, animationModels)))
    {
        m_PreviewError = u8"균형 회복용 상체 클립 Slow Jog Backwards를 등록하지 못했습니다.";
        character->Destroy();
        return;
    }
    motionClips.push_back({backwardJog, PARS::MotionFrameUsage::BalanceUpperBody});
    const std::array<const char*, 4> shoveNames = {"ShoveFallForward", "ShoveFallBackward", "ShoveFallLeft", "ShoveFallRight"};
    std::array<uint32_t, 4> shoveClips;
    for (size_t direction = 0; direction < shoveNames.size(); ++direction)
    {
        const char* name = shoveNames[direction];
        const std::wstring path = convertedDirectory + L"ShoveFalls/" + Utility::UTF8ToWideString(name) + L".gltf";
        shoveClips[direction] = static_cast<uint32_t>(motionSource.GetAnimationCount());
        if (!motionSource.AddAnimation(name, LoadAnimationModel(path, forceRebuild, animationModels)))
        {
            m_PreviewError = std::string(u8"낙상 클립을 등록하지 못했습니다. ") + name;
            character->Destroy();
            return;
        }
        motionClips.push_back({shoveClips[direction], PARS::MotionFrameUsage::ShoveFall});
    }
    std::array<ShoulderReactionClips, 2> shoulderClips =
    {{
        {{"ShoveReactionLeft", "ShoveReactionRight"}, {}, PARS::MotionFrameUsage::ShoveUpperBody},
        {{"ShoveReactionRearLeft", "ShoveReactionRearRight"}, {}, PARS::MotionFrameUsage::RearShoveUpperBody}
    }};
    for (ShoulderReactionClips& pair : shoulderClips)
    {
        for (size_t side = 0; side < pair.names.size(); ++side)
        {
            const std::string name = pair.names[side];
            const std::wstring path = convertedDirectory + L"ShoveReactions/" + Utility::UTF8ToWideString(name) + L".gltf";
            pair.indices[side] = static_cast<uint32_t>(motionSource.GetAnimationCount());
            if (!motionSource.AddAnimation(name, LoadAnimationModel(path, forceRebuild, animationModels)))
            {
                m_PreviewError = std::string(u8"어깨 밀침 반응 클립을 등록하지 못했습니다. ") + name;
                character->Destroy();
                return;
            }
            motionClips.push_back({pair.indices[side], pair.usage});
        }
    }
    if (!motionSource.BuildMotionFrames(motionClips, m_PreviewError))
    {
        character->Destroy();
        return;
    }
#if defined(_M_X64)
    if (m_PhysicsDemo && !RegisterRagdollAnimations(mesh, convertedDirectory, forceRebuild, animationModels, shoveClips, shoulderClips, m_PreviewError))
    {
        character->Destroy();
        return;
    }
#endif

    // [캐릭터 배치] Actor 원점은 캡슐 중심이므로, 반높이만큼 올려 캡슐 아래쪽을 지면 높이에 맞춘다.
    const float halfHeight = character->GetCapsuleComponent().GetHalfHeight();
    character->SetActorLocation(Vector3(2.0f, halfHeight, 0.0f));
#if defined(_M_X64)
    if (m_PhysicsDemo)
    {
        character->SetActorTransform(m_PhysicsDemo->GetPlayerSpawn(character->GetActorTransform(), halfHeight));
    }
    if (!m_PhysicsDemo)
#endif
    {
        // 물리 데모가 없는 미리보기에서는 모델의 경계 구 반지름을 10으로 맞춰 보기 좋게 확대한다.
        const float scale = 10.0f / float(mesh.GetLocalBounds().GetRadius());
        character->SetActorTransform(AffineTransform(Matrix3::MakeScale(scale), Vector3(0, halfHeight * scale, 0)));
    }
    m_PreviewCharacter = character->GetHandle();

    // [물리 에셋(PA) 로딩·적용] 여기서부터 충돌 형상, 질량, 물리 관절 제한 등의 설정을 준비한다.
    // 실행 작업 폴더와 관계없이 캐릭터 에셋 옆의 PA를 저장/복원한다.
    const std::wstring defaultPAPath = root + L"Mixamo.physics.json";
    const int pathLength = static_cast<int>(defaultPAPath.size());
    const int utf8Length = WideCharToMultiByte(CP_UTF8, 0, defaultPAPath.data(), pathLength, nullptr, 0, nullptr, nullptr);
    m_DefaultPAPath.resize(utf8Length);
    if (utf8Length > 0)
    {
        WideCharToMultiByte(CP_UTF8, 0, defaultPAPath.data(), pathLength, &m_DefaultPAPath[0], utf8Length, nullptr, nullptr);
    }
    m_CharacterPAPath = m_DefaultPAPath;
    bool loadedPA = false;
    std::string loadError;
    if (GetFileAttributesW(defaultPAPath.c_str()) != INVALID_FILE_ATTRIBUTES)
    {
        PARS::PhysicsAsset savedPA;
        // Load는 JSON 파일을 읽고, SetPhysicsAsset은 본 이름 호환성을 검사한 뒤 메시 컴포넌트에 적용한다.
        loadedPA = savedPA.Load(m_DefaultPAPath, loadError) && mesh.SetPhysicsAsset(savedPA, loadError);
    }
    else if (GetLastError() != ERROR_FILE_NOT_FOUND && GetLastError() != ERROR_PATH_NOT_FOUND)
    {
        loadError = u8"기본 PA 파일에 접근할 수 없습니다.";
    }
    if (loadedPA)
    {
        m_RagdollMessage = u8"저장된 기본 PA를 자동 적용했습니다: " + m_DefaultPAPath;
    }
    else
    {
        // 저장된 PA가 없거나 읽기·적용에 실패하면, 기준 스켈레톤과 포즈로 기본 PA 생성을 시도한다.
        PARS::PhysicsSkeleton physicsSkeleton;
        PARS::PhysicsAsset defaultPA;
        const std::vector<GraphNode> reference(models[0]->m_SceneGraph.get(), models[0]->m_SceneGraph.get() + models[0]->m_NumNodes);
        if (mesh.BuildPhysicsSkeleton(physicsSkeleton, m_RagdollMessage) &&
            PARS::BuildMixamoPhysicsAsset(physicsSkeleton, reference, defaultPA, m_RagdollMessage) &&
            mesh.SetPhysicsAsset(defaultPA, m_RagdollMessage))
        {
            m_RagdollMessage = u8"코드에서 생성한 Mixamo 기본 PA를 적용했습니다.";
        }
        if (!loadError.empty())
        {
            m_RagdollMessage = u8"저장된 PA를 불러오지 못했습니다: " + loadError + "\n" + m_RagdollMessage;
        }
    }
    // [애니메이션 재생·조작 연결] 등록한 0번 클립(Idle)을 처음부터 반복 재생하도록 설정한다.
    mesh.GetAnimInstance().PlayAnimation(0);
    PreviewAnimInstance* animation = GetPreviewAnimation();
    bool characterControl = false;
#if defined(_M_X64)
    characterControl = m_PhysicsDemo != nullptr;
#endif
    // 물리 데모에서는 실제 이동 속도에 맞춰 Idle/Walking/Slow Run을 선택하도록 한다.
    animation->SetLocomotionEnabled(characterControl);
    if (characterControl)
    {
        animation->SetAutoCycleEnabled(false);
        m_SpringArm = &character->CreateDefaultSubobject<PARS::SpringArmComponent>("SpringArmComponent");
        m_SpringArm->AttachToComponent(character->GetCapsuleComponent());
        m_SpringArm->SetRelativeLocation(Vector3(0, .55f, 0));
        // 래그돌의 최종 위치와 렌더 프레임 시간을 사용하도록 World::Tick 뒤에 갱신한다.
        m_SpringArm->SetTickEnabled(false);
        PARS::PlayerController* player = m_World.SpawnActor<PARS::PlayerController>("PlayerController");
        if (player && player->Possess(*character))
        {
            m_PlayerController = player->GetHandle();
        }
    }

    // Startup() -> LoadAnimationPreview() -> 여기: 프레임 갱신 없이 Actor 초기화를 실행하는 실제 호출 위치다.
    // [캐릭터 초기화] 설정을 마친 Actor의 BeginPlay를 실행하고, 현재 포즈에 맞춰 PA 물리 객체를 생성한다.
    m_World.InitializePendingActors();
#if defined(_M_X64)
    if (m_PhysicsDemo && mesh.GetPhysicsAsset())
    {
        // 플레이어는 기본 키네마틱 상태로 시작하고, 몸통 캡슐은 공통 설정으로 생성한다.
        m_ImpactTest = std::make_unique<RagdollImpactTest>(m_World, m_DummyFootSoles);
        const size_t impactDirectory = m_DefaultPAPath.find_last_of("/\\");
        m_ImpactTest->LoadBodyImpactSettings(*character,
            m_DefaultPAPath.substr(0, impactDirectory + 1) + "CharacterImpact.settings.json");
        m_ImpactTest->LoadImpactSettings(*character,
            m_DefaultPAPath.substr(0, impactDirectory + 1) + "Projectile.settings.json");
        const std::shared_ptr<const Model> dummyMesh = Renderer::LoadModel(characterDirectory + L"Gameplay/Erika Archer.gltf", forceRebuild);
        RagdollImpactTest::RegisterAnimations registerDummyAnimations = [convertedDirectory, forceRebuild, animationModels,
            shoveClips, shoulderClips](PARS::SkeletalMeshComponent& dummy, std::string& error) mutable -> bool
        {
            return RegisterRagdollAnimations(dummy, convertedDirectory, forceRebuild, animationModels, shoveClips, shoulderClips, error);
        };
        uint32_t patrol = 0;
        CommandLineArgs::GetInteger(L"dummypatrol", patrol);
        // 단일 정지 표적을 쓰는 자동 검증 외에는 맵의 순찰조를 준비하고, 순찰 입력은 따로 켠다.
        const bool preparePatrolGroup = !IsAutomatedViewerRun() || patrol != 0;
        if (!m_ImpactTest->ConfigureMap(*m_PhysicsDemo) ||
            !m_ImpactTest->Initialize(dummyMesh, *mesh.GetPhysicsAsset(), motionSource, std::move(registerDummyAnimations), preparePatrolGroup) ||
            !m_ImpactTest->SetPatrolEnabled(patrol != 0))
        {
            m_RagdollMessage = m_ImpactTest->GetStatusMessage();
            m_ImpactTest.reset();
        }
        else
        {
            m_ImpactTest->LoadDummySupportSettings(root + L"DummySupport.settings.json");
        }
    }
    m_PlayerFootSoles.LoadProjectionSettings(root + L"PlayerSupport.settings.json", mesh);
    LoadFootDebugDisplaySettings(root + L"FootDebug.settings.json");
#else
    SetPlayerFootDebugVisible(m_PlayerFootDebugVisible);
#endif
    GraphicsContext& context = GraphicsContext::Begin(L"Initialize Character Pose");
    // 현재 포즈의 스키닝 행렬 등 렌더 데이터를 준비하고, GPU 명령 완료를 기다린다.
    Renderer::UpdateWorldRenderData(m_World, context);
    context.Finish(true);
    m_PreviewReady = true;
    ResetPreviewCamera();
    m_MeshViewer = std::make_unique<SkeletalMeshViewer>();
    LoadViewerAnimations(convertedDirectory, forceRebuild, animationModels);
    if (!m_MeshViewer->Initialize(models[0], animationModels, characterDirectory, forceRebuild))
    {
        m_MeshViewer.reset();
    }
    else if (mesh.GetPhysicsAsset())
    {
        m_MeshViewer->SetPhysicsAsset(*mesh.GetPhysicsAsset(), m_PreviewError);
        m_MeshViewer->SetDefaultPhysicsAssetPath(m_DefaultPAPath);
        m_MeshViewer->CompletePhysicsSave(loadedPA, m_RagdollMessage);
    }
#if defined(_M_X64)
    if (m_World.GetPhysicsWorld())
    {
        m_Comparison = std::make_unique<RagdollComparisonRunner>(*m_World.GetPhysicsWorld(), models, kPreviewNames, kPreviewCount);
        std::wstring report;
        if (CommandLineArgs::GetString(L"comparisontest", report) && mesh.GetPhysicsAsset())
        {
            RunRagdollComparisonValidation(*m_Comparison, *mesh.GetPhysicsAsset(), *m_World.GetPhysicsWorld(), report);
            m_RagdollTestDone = true;
        }
        uint32_t comparisonPreview = 0;
        if (!m_RagdollTestDone && CommandLineArgs::GetInteger(L"comparisonpreview", comparisonPreview) &&
            comparisonPreview && mesh.GetPhysicsAsset())
        {
            m_Comparison->RequestLocomotionComparison(m_MeshViewer ? &m_MeshViewer->GetPhysicsAsset() : nullptr,
                mesh.GetPhysicsAsset());
        }
    }
#endif
}

void ModelViewer::SetPlayerFootDebugVisible(bool visible)
{
    m_PlayerFootDebugVisible = visible;
#if defined(_M_X64)
    m_PlayerFootSoles.SetVisible(visible);
#endif
    if (PARS::Character* player = GetPreviewCharacter())
    {
        player->GetMesh().SetFootCandidateDebugVisible(visible);
    }
}

#if defined(_M_X64)
void ModelViewer::LoadFootDebugDisplaySettings(const std::wstring& path)
{
    m_FootDebugSettingsPath = path;
    m_FootDebugSettings.Load(path, m_FootDebugSettingsMessage);
    m_PlayerFootSoles.SetDisplaySettings(m_FootDebugSettings.player);
    m_DummyFootSoles.SetDisplaySettings(m_FootDebugSettings.dummy);
    SetPlayerFootDebugVisible(m_FootDebugSettings.player.visible);
    m_ContactOverlayVisible = m_FootDebugSettings.contactOverlay;
    if (PhysicsWorld* physics = m_World.GetPhysicsWorld())
    {
        physics->SetCapsuleDebugVisible(m_FootDebugSettings.movementCapsule);
    }
    if (m_ImpactTest)
    {
        m_ImpactTest->SetBodyImpactCapsuleVisible(m_FootDebugSettings.bodyImpactCapsule);
        m_ImpactTest->SetFootCandidateDebugVisible(m_FootDebugSettings.dummyFootState);
    }
}

FootDebugDisplaySettings ModelViewer::GetFootDebugDisplaySettings() const
{
    // 미리보기에 물리 월드나 더미가 없어도 해당 표시 선택은 보존한다.
    FootDebugDisplaySettings settings = m_FootDebugSettings;
    settings.player = m_PlayerFootSoles.GetDisplaySettings();
    settings.dummy = m_DummyFootSoles.GetDisplaySettings();
    settings.contactOverlay = m_ContactOverlayVisible;
    if (const PhysicsWorld* physics = m_World.GetPhysicsWorld())
    {
        settings.movementCapsule = physics->IsCapsuleDebugVisible();
    }
    if (m_ImpactTest)
    {
        settings.bodyImpactCapsule = m_ImpactTest->IsBodyImpactCapsuleVisible();
        settings.dummyFootState = m_ImpactTest->IsFootCandidateDebugVisible();
    }
    return settings;
}

bool ModelViewer::SaveFootDebugDisplaySettings()
{
    m_FootDebugSettings = GetFootDebugDisplaySettings();
    return m_FootDebugSettings.Save(m_FootDebugSettingsPath, m_FootDebugSettingsMessage);
}
#endif

void ModelViewer::SelectPreview(uint32_t index)
{
    if (PreviewAnimInstance* animation = GetPreviewAnimation())
    {
        animation->SelectAnimation(index);
    }
}

PreviewAnimInstance* ModelViewer::GetPreviewAnimation() const
{
    PARS::Character* character = GetPreviewCharacter();
    return character ? dynamic_cast<PreviewAnimInstance*>(&character->GetMesh().GetAnimInstance()) : nullptr;
}

void ModelViewer::RenderModels(Renderer::MeshSorter& sorter)
{
    const PARS::Actor* hiddenActor = nullptr;
#if defined(_M_X64)
    if (m_Comparison && m_Comparison->IsShowingScene())
    {
        Renderer::AddWorldMeshes(m_Comparison->GetWorld(), sorter);
        return;
    }
    if (m_PhysicsDemo)
    {
        m_PhysicsDemo->RenderScenery(sorter);
        hiddenActor = IsLandingPlanOnlyViewActive() ? GetPreviewCharacter() : nullptr;
    }
#endif
    Renderer::AddWorldMeshes(m_World, sorter, hiddenActor);
    m_ModelInst.Render(sorter);
}

void ModelViewer::ResetPreviewCamera()
{
    m_IsAiming = false;
    if (m_SpringArm)
    {
        m_SpringArm->ResetLagState();
    }
    m_Camera.SetZRange(0.1f, 1000.0f);
#if defined(_M_X64)
    if (m_PhysicsDemo)
    {
        m_Camera.SetZRange(0.1f, 100.0f);
        m_ControlYaw = XM_PI;
        const bool gatehouse = m_PhysicsDemo->GetMap() == PhysicsDemo::MapId::Gatehouse;
        m_ControlPitch = gatehouse ? -0.23f : 0.28f;
        if (m_SpringArm)
        {
            PARS::SpringArmComponent::Settings settings = m_SpringArm->GetSettings();
            settings.collisionTest = gatehouse;
            m_SpringArm->SetSettings(settings);
        }
        if (GetPlayerController() && !m_FreeCamera)
        {
            UpdateFollowCamera();
            return;
        }
        m_Camera.SetEyeAtUp(Vector3(5, 3.2f, 7), Vector3(1, 1.8f, 0), Vector3(kYUnitVector));
        FlyingFPSCamera* controller = new FlyingFPSCamera(m_Camera, Vector3(kYUnitVector));
        controller->SetMoveSpeed(5.0f);
        m_CameraController.reset(controller);
        return;
    }
#endif
    PARS::Character* character = GetPreviewCharacter();
    if (!m_PreviewReady || !character)
    {
        m_CameraController.reset(new OrbitCamera(m_Camera, BoundingSphere(Vector3(0, 8, 0), 14.0f)));
        return;
    }
    // 세 애니메이션 모두에서 손과 발이 화면에 들어오도록 여유 공간을 둔다.
    const BoundingSphere bounds = character->GetMesh().GetModelInstance().GetBoundingSphere();
    m_CameraController.reset(new OrbitCamera(m_Camera,
        BoundingSphere(bounds.GetCenter(), bounds.GetRadius() * 1.4f), Vector3(kYUnitVector)));
}

void ModelViewer::SetFreeCamera(bool freeCamera)
{
    m_IsAiming = false;
    m_FreeCamera = freeCamera;
    if (PARS::PlayerController* player = GetPlayerController())
    {
        player->SetInputEnabled(!freeCamera);
    }
    if (freeCamera)
    {
        FlyingFPSCamera* camera = new FlyingFPSCamera(m_Camera, Vector3(kYUnitVector));
        camera->SetMoveSpeed(5.0f);
        m_CameraController.reset(camera);
    }
    else
    {
        const Math::Vector3 forward = m_Camera.GetForwardVec();
        m_ControlYaw = std::atan2(float(forward.GetX()), float(forward.GetZ()));
        m_ControlPitch = Clamp(std::asin(Clamp(-float(forward.GetY()), -1.0f, 1.0f)), -1.1f, 1.1f);
        if (m_SpringArm)
        {
            m_SpringArm->ResetLagState();
        }
    }
}

void ModelViewer::UpdateCharacterInput(float deltaTime, bool mouseLook)
{
    using namespace GameInput;
    PARS::PlayerController* player = GetPlayerController();
    if (!player)
    {
        return;
    }
#if defined(_M_X64)
    if (m_Comparison && m_Comparison->IsShowingScene())
    {
        player->SetInputEnabled(false);
        return;
    }
#endif
    if (m_MeshViewer && m_MeshViewer->WantsInput())
    {
        player->SetInputEnabled(false);
        return;
    }
    if (IsFirstPressed(kKey_tab))
    {
        SetFreeCamera(!m_FreeCamera);
    }
    PARS::Character* character = GetPreviewCharacter();
    player->SetInputEnabled(!m_FreeCamera && character && character->CanControlMovement());
    if (m_FreeCamera)
    {
        return;
    }
    m_ControlYaw -= GetAnalogInput(kAnalogRightStickX) * deltaTime * 2.0f;
    m_ControlPitch -= GetAnalogInput(kAnalogRightStickY) * deltaTime * 2.0f;
    if (mouseLook)
    {
        m_ControlYaw -= GetAnalogInput(kAnalogMouseX);
        m_ControlPitch -= GetAnalogInput(kAnalogMouseY);
    }
    m_ControlYaw = std::remainder(m_ControlYaw, XM_2PI);
    m_ControlPitch = Clamp(m_ControlPitch, -1.1f, 1.1f);
    player->SetControlYaw(m_ControlYaw);
    player->SetMoveInput(float(IsPressed(kKey_w)) - float(IsPressed(kKey_s)) + GetAnalogInput(kAnalogLeftStickY),
        float(IsPressed(kKey_d)) - float(IsPressed(kKey_a)) + GetAnalogInput(kAnalogLeftStickX),
        IsPressed(kKey_lshift) || IsPressed(kKey_rshift) || IsPressed(kLThumbClick));
}

void ModelViewer::UpdateFollowCamera(float deltaTime)
{
    PARS::Character* character = GetPreviewCharacter();
    if (!character || !m_SpringArm)
    {
        return;
    }
    // 액티브 래그돌의 골반 진동이 카메라에 전달되지 않도록 캡슐 중심을 따라간다.
    const bool followPelvis = character->GetMesh().GetPhysicsMode() == PARS::PhysicsAnimationMode::PassiveRagdoll;
    const Vector3 target = followPelvis
        ? character->GetMesh().GetRagdoll().GetPosition() + Vector3(0, .25f, 0)
        : character->GetActorLocation() + Vector3(0, .55f, 0);
    m_SpringArm->SetWorldTransform(AffineTransform(Matrix3(kIdentity), target));
    m_SpringArm->SetControlRotation(m_ControlYaw, m_ControlPitch);
    m_SpringArm->UpdateArm(deltaTime, m_IsAiming);
    m_Camera.SetPosition(m_SpringArm->GetCameraLocation());
    m_Camera.SetLookDirection(m_SpringArm->GetViewDirection(), Vector3(kYUnitVector));
    m_Camera.Update();
}

void ModelViewer::Cleanup(void)
{
    ReleaseViewportMouse();
    m_PendingSavedPA.reset();
    m_PendingPASavePath.clear();
    // GameCore는 Cleanup 전에 GPU 작업 완료를 기다린다. 컴포넌트가 렌더러와 물리 서비스를
    // 아직 사용할 수 있는 동안 Actor의 수명을 종료한다.
    m_MeshViewer.reset();
#if defined(_M_X64)
    m_Comparison.reset();
    m_ImpactTest.reset();
#endif
    m_PreviewCharacter = {};
    m_PlayerController = {};
    m_SpringArm = nullptr;
    m_World.Clear();
#if defined(_M_X64)
    if (m_PhysicsDemo)
    {
        m_PhysicsDemo->Cleanup();
        m_PhysicsDemo.reset();
    }
#endif
    m_ModelInst = nullptr;

    g_IBLTextures.clear();

#ifdef LEGACY_RENDERER
    if (m_SponzaStarted)
    {
        Sponza::Cleanup();
    }
#endif

    Renderer::Shutdown();
}

namespace Graphics
{
    extern EnumVar DebugZoom;
}

bool ModelViewer::HasSettingsPanel() const
{
#if defined(_M_X64)
    return m_PreviewMode || m_PhysicsDemo != nullptr;
#else
    return m_PreviewMode;
#endif
}

void ModelViewer::UpdateSceneViewport()
{
    const ImGuiViewport* display = ImGui::GetMainViewport();
    const float width = (std::max)(1.0f, display->Size.x);
    const float height = (std::max)(1.0f, display->Size.y);
    const float menuHeight = m_PreviewMode ? (std::min)(ImGui::GetFrameHeight(), height - 1.0f) : 0.0f;
    m_SceneOrigin = ImVec2(display->Pos.x, display->Pos.y + menuHeight);
    m_SceneSize = ImVec2(width, height - menuHeight);

    const bool hasPanel = HasSettingsPanel();
    if (hasPanel && ImGui::IsKeyPressed(ImGuiKey_F1, false))
    {
        m_SettingsPanelVisible = !m_SettingsPanelVisible;
    }
    if (hasPanel && m_SettingsPanelVisible)
    {
        const float minimumPanel = (std::min)(320.0f, width * .45f);
        const float minimumScene = (std::min)(360.0f, width * .5f);
        const float panelWidth = (std::max)(minimumPanel, (std::min)(m_SettingsPanelWidth, width - minimumScene));
        m_SceneSize.x = (std::max)(1.0f, std::round(width - panelWidth));
    }

    // 창 좌표의 장면 경계를 장면 버퍼 픽셀로 옮긴다. 창과 내부 렌더 해상도는 다를 수 있다.
    const LONG bufferWidth = static_cast<LONG>(g_SceneColorBuffer.GetWidth());
    const LONG bufferHeight = static_cast<LONG>(g_SceneColorBuffer.GetHeight());
    m_MainScissor.left = 0;
    m_MainScissor.top = (std::min)(bufferHeight - 1L, std::lround(menuHeight * bufferHeight / height));
    m_MainScissor.right = (std::max)(1L, std::lround(m_SceneSize.x * bufferWidth / width));
    m_MainScissor.bottom = bufferHeight;
    TemporalEffects::GetJitterOffset(m_MainViewport.TopLeftX, m_MainViewport.TopLeftY);
    m_MainViewport.TopLeftY += static_cast<float>(m_MainScissor.top);
    m_MainViewport.Width = static_cast<float>(m_MainScissor.right);
    m_MainViewport.Height = static_cast<float>(bufferHeight - m_MainScissor.top);
    m_MainViewport.MinDepth = 0.0f;
    m_MainViewport.MaxDepth = 1.0f;
    m_Camera.SetAspectRatio(hasPanel ? m_SceneSize.y / m_SceneSize.x : m_MainViewport.Height / m_MainViewport.Width);
}

bool ModelViewer::UpdateViewportMouse()
{
    if (GetForegroundWindow() != GameCore::g_hWnd || IsIconic(GameCore::g_hWnd))
    {
        ReleaseViewportMouse();
        return false;
    }

    const bool wasCaptured = m_ViewportMouseCaptured;
    const ImVec2 sceneEnd(m_SceneOrigin.x + m_SceneSize.x, m_SceneOrigin.y + m_SceneSize.y);
    if (!wasCaptured && (ImGui::GetIO().WantCaptureMouse || !ImGui::IsMouseClicked(ImGuiMouseButton_Left) ||
        !ImGui::IsMouseHoveringRect(m_SceneOrigin, sceneEnd, false)))
    {
        return false;
    }

    // 화면 좌표로 변환한 장면에만 커서를 가둔다. 카메라는 화면 가장자리에서도 DirectInput 상대 이동량을 받는다.
    const ImVec2 displayOrigin = ImGui::GetMainViewport()->Pos;
    POINT topLeft{std::lround(m_SceneOrigin.x - displayOrigin.x), std::lround(m_SceneOrigin.y - displayOrigin.y)};
    if (!ClientToScreen(GameCore::g_hWnd, &topLeft))
    {
        ReleaseViewportMouse();
        return false;
    }
    const RECT bounds{topLeft.x, topLeft.y, topLeft.x + std::lround(m_SceneSize.x), topLeft.y + std::lround(m_SceneSize.y)};
    if (!ClipCursor(&bounds))
    {
        ReleaseViewportMouse();
        return false;
    }

    if (!wasCaptured)
    {
        m_ViewportMouseCaptured = true;
        ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NoMouse;
        ImGui::SetWindowFocus(nullptr);
    }
    ImGui::SetMouseCursor(ImGuiMouseCursor_None);

    // 진입 클릭과 그 직전까지의 마우스 이동은 발사나 카메라 회전에 쓰지 않는다.
    return wasCaptured;
}

void ModelViewer::ReleaseViewportMouse()
{
    if (!m_ViewportMouseCaptured)
    {
        return;
    }
    ClipCursor(nullptr);
    ImGui::GetIO().ConfigFlags &= ~ImGuiConfigFlags_NoMouse;
    ImGui::SetMouseCursor(ImGuiMouseCursor_Arrow);
    m_ViewportMouseCaptured = false;
    m_IsAiming = false;
}

void ModelViewer::Update(float deltaT)
{
#if defined(_M_X64)
    if (m_PendingMap != PhysicsDemo::MapId::Count)
    {
        const PhysicsDemo::MapId requested = m_PendingMap;
        m_PendingMap = PhysicsDemo::MapId::Count;
        EnterMap(requested);
        deltaT = 0.0f;
    }
    if (m_MapSelectionVisible)
    {
        ReleaseViewportMouse();
        m_IsAiming = false;
        if (PARS::PlayerController* player = GetPlayerController())
        {
            player->SetInputEnabled(false);
        }
        return;
    }
#endif
    // deltaT는 이번 프레임의 경과 시간(초)이다. 이 Update 구간의 실행 시간을 프로파일러에 기록한다.
    ScopedTimer _prof(L"Update State");
    if (m_PendingSavedPA)
    {
        Graphics::g_CommandManager.IdleGPU();
        ApplyPendingPhysicsAssetSave();
    }
#if defined(_M_X64)
    // [1. 비교 실험 갱신] 비교용 월드는 아래의 플레이어 월드(m_World)와 별도로 진행한다.
    if (m_Comparison)
    {
        // UI의 플레이어 조작 복귀 요청을 읽고 지운다. 실제 입력/카메라 복구는 아래에서 수행한다.
        const bool returnToPlayer = m_Comparison->ConsumePlayerControlRequest();
        // 예약된 비교 시작/초기화 요청을 처리한다. 객체를 교체할 때는 내부에서 GPU 완료를 기다린다.
        m_Comparison->ProcessRequests();
        // 비교가 실행 중이면 경과 시간을 누적해 1/60초 단위로 비교 시뮬레이션과 측정 기록을 갱신한다.
        m_Comparison->Advance(deltaT);
        if (!m_WasComparing && m_Comparison->IsShowingScene())
        {
            // 비교 화면에 처음 들어올 때, 나중에 복원할 카메라 모드를 저장한다.
            m_PreComparisonFreeCamera = m_FreeCamera;
        }
        // 비교 화면을 비춰 달라는 요청을 한 번만 소비한다.
        if (m_Comparison->ConsumeFocusRequest() && m_Comparison->IsShowingScene())
        {
            // 비교 경로의 중심을 바라보도록 카메라의 위치, 주시점, 위쪽 방향을 설정한다.
            const Math::Vector3 target = m_Comparison->GetViewCenter();
            m_Camera.SetEyeAtUp(target + Vector3(5, 3, 7), target, Vector3(kYUnitVector));
            // 플레이어 조작을 끄고 자유 카메라를 사용한다.
            SetFreeCamera(true);
            // 설정한 카메라 자세로 뷰/투영 결합 행렬과 프러스텀을 갱신한다.
            m_Camera.Update();
            if (m_MeshViewer)
            {
                // 비교 화면을 조작할 수 있도록 메시 에디터 창을 닫는다.
                m_MeshViewer->Close();
            }
        }
        if (returnToPlayer || (m_WasComparing && !m_Comparison->IsShowingScene()))
        {
            if (returnToPlayer && m_MeshViewer)
            {
                // 플레이어에게 조작권을 돌려줄 때 메시 에디터도 닫는다.
                m_MeshViewer->Close();
            }
            // 명시적인 복귀 요청이면 플레이어 카메라로, 비교 화면 종료면 이전 카메라 모드로 돌아간다.
            SetFreeCamera(returnToPlayer ? false : m_PreComparisonFreeCamera);
            // 복원한 모드에 맞춰 카메라 위치와 추적 지연 상태를 초기화한다.
            ResetPreviewCamera();
        }
        // 다음 프레임에서 비교 화면 진입/종료를 판별할 수 있도록 현재 상태를 저장한다.
        m_WasComparing = m_Comparison->IsShowingScene();
    }
#endif

    // [2. 삭제 처리] Destroy가 예약된 Actor의 리소스를 안전한 시점에 회수한다.
    if (m_World.HasPendingDestroy())
    {
        // 이전 GPU 프레임이 Actor 메시를 아직 참조할 수 있다. 삭제할 때만 완료를 기다리며,
        // 일반적인 월드 갱신에서는 GPU가 유휴 상태가 되도록 강제하지 않는다.
        g_CommandManager.IdleGPU();
        // 삭제 대기 Actor의 EndPlay를 호출하고 실제 객체 메모리를 해제한다.
        m_World.CollectGarbage();
    }

    // [3. 입력과 자유 카메라] 패드 숄더 버튼을 처음 누른 프레임에 디버그 화면 배율을 변경한다.
    if (GameInput::IsFirstPressed(GameInput::kLShoulder))
    {
        DebugZoom.Decrement();
    }
    else if (GameInput::IsFirstPressed(GameInput::kRShoulder))
    {
        DebugZoom.Increment();
    }

    // 메시 뷰어의 카메라 맞춤과 텍스트 입력에는 F 단축키를 양보한다.
    // 물리 고정 간격은 유지하고 게임 시간의 진행 속도만 바꾼다.
    const bool viewerShortcutsEnabled = !(m_MeshViewer && m_MeshViewer->WantsInput()) && !ImGui::GetIO().WantTextInput;
    if (viewerShortcutsEnabled && ImGui::IsKeyPressed(ImGuiKey_F, false))
    {
        const float timeScale = m_World.GetPhysicsTimeScale() < 1.0f ? 1.0f : 0.1f;
        m_World.SetPhysicsTimeScale(timeScale);
    }

#if defined(_M_X64)
    if (m_PhysicsDemo && viewerShortcutsEnabled && ImGui::IsKeyPressed(kMapDebugShortcut, false))
    {
        m_MapDebugVisible = !m_MapDebugVisible;
    }
    // 더미 검사 단축키는 메시 편집이나 텍스트 입력 중에는 처리하지 않는다.
    if (m_ImpactTest && viewerShortcutsEnabled && !(m_Comparison && m_Comparison->IsShowingScene()))
    {
        if (ImGui::IsKeyPressed(ImGuiKey_T, false))
        {
            m_ImpactTest->SetContactCheckEnabled(!m_ImpactTest->IsContactCheckEnabled());
        }
        if (ImGui::IsKeyPressed(ImGuiKey_P, false))
        {
            if (m_World.IsPhysicsPaused())
            {
                m_ImpactTest->ResumeSimulation();
            }
            else
            {
                m_World.SetPhysicsPaused(true);
            }
        }
        if (ImGui::IsKeyPressed(ImGuiKey_G, false))
        {
            m_ImpactTest->Reset();
        }
    }
#endif

    UpdateSceneViewport();
    const bool mouseLook = UpdateViewportMouse();
    // 조작 가능 여부, 카메라 조준 방향, 이동/달리기 입력을 설정한다. 실제 이동은 아래 World::Tick에서 처리한다.
    UpdateCharacterInput(deltaT, mouseLook);

#if defined(_M_X64)
    const PARS::PlayerController* player = GetPlayerController();
    PARS::Character* character = GetPreviewCharacter();
    const bool controlsPlayer = player && player->IsInputEnabled() && character && !m_FreeCamera;
    const ImGuiIO& io = ImGui::GetIO();
    const bool beginAim = mouseLook && GameInput::IsFirstPressed(GameInput::kMouse1);
    m_IsAiming = controlsPlayer && GameInput::IsPressed(GameInput::kMouse1) && (m_IsAiming || beginAim);
    if (character)
    {
        character->GetCharacterMovement().SetAimFacing(m_IsAiming, m_ControlYaw);
    }
#endif

    // 플레이어 추적 카메라를 사용하지 않고, 메시 에디터가 입력을 점유하지 않을 때 카메라를 직접 조작한다.
    if ((!GetPlayerController() || m_FreeCamera) && !(m_MeshViewer && m_MeshViewer->WantsInput()))
    {
        m_CameraController->EnableMouseInput(mouseLook);
        m_CameraController->Update(deltaT);
    }

    // 이후 스키닝 행렬/상수 버퍼 등의 렌더 데이터 갱신에 사용할 GPU 명령 기록을 시작한다.
    GraphicsContext& gfxContext = GraphicsContext::Begin(L"Scene Update");
    // [4. 플레이어 월드 갱신] 새 Actor 초기화 -> 입력 반영 -> 이동/애니메이션/물리 -> 최종 포즈 순으로 처리한다.
    // 물리 스텝에서는 FixedTick으로 PD 목표와 보상 토크 등을 준비한 뒤 PhysX simulate/fetchResults를 실행한다.
    // deltaT를 누적해 고정 간격으로 진행하므로, 한 렌더 프레임의 물리 스텝 수는 0회 이상일 수 있다.
    m_World.Tick(deltaT);

#if defined(_M_X64)
    if (m_PhysicsDemo)
    {
        // 물리 디버거(PVD) 연결 상태를 갱신한다.
        // 월드 물리 계산은 바로 위 World::Tick에서 수행한다.
        m_PhysicsDemo->Update(deltaT);
        if (m_ImpactTest)
        {
            m_ImpactTest->Update();
        }
    }
    // 물리 틱에서 플레이어가 넘어졌다면 이 프레임부터 조준 자세와 발사를 해제한다.
    character = GetPreviewCharacter();
    const bool canAimNow = controlsPlayer && character && character->CanControlMovement();
    m_IsAiming = m_IsAiming && canAimNow;
#endif
    if (GetPlayerController() && !m_FreeCamera)
    {
        // [5. 추적 카메라] 이동/물리 처리 후의 캐릭터 위치를 따라 스프링암의 충돌·지연과 카메라를 갱신한다.
        UpdateFollowCamera(deltaT);
    }
#if defined(_M_X64)
    // 이번 프레임의 이동과 카메라 회전을 반영해 장면 뷰포트 중앙의 시선으로 발사한다.
    const bool fireKey = !io.WantCaptureKeyboard && GameInput::IsFirstPressed(GameInput::kKey_r);
    const bool fireMouse = m_IsAiming && mouseLook && GameInput::IsFirstPressed(GameInput::kMouse0);
    if (m_ImpactTest && canAimNow && (fireKey || fireMouse))
    {
        if (m_IsAiming)
        {
            m_ImpactTest->FireAimed(*character, m_Camera.GetPosition(), m_Camera.GetForwardVec());
        }
        else
        {
            m_ImpactTest->FireFrom(*character);
        }
    }
    if (m_Comparison)
    {
        if (m_Comparison->ShouldFollowCamera())
        {
            // 비교 추적 옵션이 켜져 있으면 비교 경로의 현재 중심을 바라보도록 카메라를 갱신한다.
            const Math::Vector3 target = m_Comparison->GetViewCenter();
            m_Camera.SetEyeAtUp(target + Vector3(5, 3, 7), target, Vector3(kYUnitVector));
            m_Camera.Update();
        }
        // 비교용 월드의 최종 포즈를 스키닝 행렬과 GPU 렌더 데이터에 반영한다.
        Renderer::UpdateWorldRenderData(m_Comparison->GetWorld(), gfxContext);
    }
#endif

    // [6. 렌더 데이터 준비] 플레이어 월드에서 BeginPlay를 마친 메시들의 최종 포즈를 GPU 데이터에 반영한다.
    Renderer::UpdateWorldRenderData(m_World, gfxContext);
    // -model 등으로 로드한 독립 모델의 애니메이션/변환을 갱신한다. 모델이 없으면 내부에서 즉시 반환한다.
    m_ModelInst.Update(gfxContext, deltaT);

    if (m_MeshViewer)
    {
        // 메시 에디터가 열려 있고 메시가 있으면, 에디터 전용 월드의 Tick을 진행한다.
        m_MeshViewer->Update(deltaT);
    }

    // 기록한 GPU 갱신 명령을 제출한다. 인자 기본값이 false이므로 여기서는 GPU 완료를 기다리지 않는다.
    gfxContext.Finish();
}

void ModelViewer::ApplyPendingPhysicsAssetSave()
{
    std::unique_ptr<PARS::PhysicsAsset> pending = std::move(m_PendingSavedPA);
    PARS::Character* character = GetPreviewCharacter();
    if (!character || !m_MeshViewer || !pending)
    {
        return;
    }
    const PARS::PhysicsAsset& asset = *pending;
    std::vector<PARS::SkeletalMeshComponent*> meshes{&character->GetMesh()};
#if defined(_M_X64)
    if (m_ImpactTest)
    {
        for (size_t index = 0; index < m_ImpactTest->GetDummyCount(); ++index)
        {
            if (PARS::Character* dummy = m_ImpactTest->GetDummy(index))
            {
                meshes.push_back(&dummy->GetMesh());
            }
        }
    }
#endif
    std::vector<PARS::PhysicsAsset> previous;
    for (PARS::SkeletalMeshComponent* mesh : meshes)
    {
        if (!mesh->GetPhysicsAsset())
        {
            m_MeshViewer->CompletePhysicsSave(false, u8"적용할 캐릭터에 기존 PA가 없습니다.");
            return;
        }
        previous.push_back(*mesh->GetPhysicsAsset());
    }
    bool saved = false;
    std::string error;
    // 기존 캐릭터에서 실제 물리 상태를 생성할 수 있는지 확인한 뒤 파일을 교체한다.
    size_t applied = 0;
    for (PARS::SkeletalMeshComponent* mesh : meshes)
    {
        if (!mesh->SetPhysicsAsset(asset, error, true))
        {
            break;
        }
        ++applied;
    }
    if (applied == meshes.size())
    {
        saved = asset.Save(m_PendingPASavePath, error);
    }
    if (saved)
    {
#if defined(_M_X64)
        if (m_ImpactTest)
        {
            m_ImpactTest->RememberPhysicsAsset(asset);
        }
#endif
        m_RagdollMessage = u8"PA를 저장하고 플레이어와 더미에 적용했습니다. 위치·애니메이션·물리 모드를 유지하고 바디를 재생성했습니다.";
    }
    else
    {
        m_RagdollMessage = u8"PA 저장·적용 실패: " + error;
        for (size_t i = 0; i < applied; ++i)
        {
            std::string rollbackError;
            if (!meshes[i]->SetPhysicsAsset(previous[i], rollbackError, true))
            {
                m_RagdollMessage += u8"\n기존 PA 복원 실패: " + rollbackError;
            }
        }
    }
    m_MeshViewer->CompletePhysicsSave(saved, m_RagdollMessage);
}

void ModelViewer::EnableActiveRagdoll(PARS::Character& character)
{
    const bool entering = !character.IsRagdoll();
    if (!character.SetPhysicsMode(PARS::PhysicsAnimationMode::ActiveRagdoll, m_RagdollMessage))
    {
        return;
    }
    if (PreviewAnimInstance* animation = GetPreviewAnimation())
    {
        animation->SetAutoCycleEnabled(false);
    }
    if (!entering || character.GetMesh().GetRagdoll().SetRootSupported(m_ActiveSupport, m_RagdollMessage))
    {
        m_RagdollMessage = u8"액티브 래그돌: 애니메이션 목표에 맞춰 물리 관절을 구동합니다.";
    }
}

void ModelViewer::DrawRagdollPanel(PARS::Character& character)
{
    if (!ImGui::CollapsingHeader(u8"래그돌 / 물리 에셋"))
    {
        return;
    }
    PARS::SkeletalMeshComponent& mesh = character.GetMesh();
    const PARS::PhysicsAsset* asset = mesh.GetPhysicsAsset();
    if (asset)
    {
        ImGui::Text(u8"적용된 PA: 바디 %zu개 / 관절 %zu개", asset->bodies.size(), asset->constraints.size());
    }
    else
    {
        ImGui::TextUnformatted(u8"물리 에셋이 적용되지 않았습니다.");
    }
    const PARS::Ragdoll& runtime = mesh.GetRagdoll();
    ImGui::Text(u8"PhysX: 바디 %zu개 / 관절 %zu개", runtime.GetBodyCount(), runtime.GetJointCount());
    if (runtime.IsActive())
    {
        ImGui::Text(u8"모드: %s", mesh.IsActiveRagdoll() ? u8"액티브 래그돌" : character.IsRagdoll() ? u8"패시브 래그돌"
                                                                                                     : u8"애니메이션");
        ImGui::Text(u8"키네마틱 바디: %zu개", runtime.GetKinematicBodyCount());
    }
    if (!mesh.GetPhysicsError().empty())
    {
        ImGui::TextWrapped("%s", mesh.GetPhysicsError().c_str());
    }
    ImGui::BeginDisabled(character.IsRagdoll());
    ImGui::SetNextItemWidth(290);
    ImGui::InputText("##CharacterPAPath", &m_CharacterPAPath);
    if (ImGui::Button(u8"캐릭터 PA 불러오기"))
    {
        PARS::PhysicsAsset candidate;
        if (candidate.Load(m_CharacterPAPath, m_RagdollMessage) && mesh.SetPhysicsAsset(candidate, m_RagdollMessage))
        {
            m_RagdollMessage = u8"PA를 불러와 플레이 캐릭터에 적용했습니다.";
        }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!m_MeshViewer || m_MeshViewer->GetPhysicsAsset().bodies.empty());
    if (ImGui::Button(u8"에디터 PA 적용") && mesh.SetPhysicsAsset(m_MeshViewer->GetPhysicsAsset(), m_RagdollMessage))
    {
        m_RagdollMessage = u8"현재 에디터 PA를 플레이 캐릭터에 적용했습니다.";
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    ImGui::BeginDisabled(!asset || mesh.HasPendingDriveSettings());
    if (ImGui::Button(u8"캐릭터 PA 저장"))
    {
        if (mesh.GetPhysicsAsset()->Save(m_CharacterPAPath, m_RagdollMessage))
        {
            m_RagdollMessage = u8"캐릭터 PA를 저장했습니다.";
        }
    }
    ImGui::EndDisabled();
    asset = mesh.GetPhysicsAsset();
    ImGui::BeginDisabled(!asset || asset->bodies.empty() || !m_World.GetPhysicsWorld());
    ImGui::BeginDisabled(mesh.GetPhysicsMode() == PARS::PhysicsAnimationMode::PassiveRagdoll);
    if (ImGui::Button(u8"패시브 래그돌") && character.StartRagdoll(m_RagdollMessage))
    {
        m_RagdollMessage = u8"패시브 래그돌: 회전 드라이브를 끄고 골반 지지를 해제했습니다.";
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(mesh.IsActiveRagdoll() || mesh.HasPendingDriveSettings());
    if (ImGui::Button(u8"액티브 래그돌"))
    {
        EnableActiveRagdoll(character);
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    bool supported = character.IsRagdoll() ? runtime.IsRootSupported() : m_ActiveSupport;
    ImGui::BeginDisabled(mesh.GetPhysicsMode() == PARS::PhysicsAnimationMode::PassiveRagdoll);
    if (ImGui::Checkbox(u8"골반 힘 / 토크 지지", &supported))
    {
        if (!character.IsRagdoll() || mesh.GetRagdoll().SetRootSupported(supported, m_RagdollMessage))
        {
            m_ActiveSupport = supported;
        }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    {
        ImGui::SetTooltip(u8"동적 골반은 제한된 힘과 토크로 애니메이션의 위치와 회전을 따라갑니다. 접촉과 충격으로 목표에서 벗어날 수 있습니다. 패시브 모드에서는 지지를 해제합니다.");
    }
    if (mesh.IsActiveRagdoll())
    {
        bool drives = runtime.AreDrivesEnabled();
        if (ImGui::Checkbox(u8"회전 드라이브", &drives))
        {
            mesh.GetRagdoll().SetDrivesEnabled(drives);
        }
        ImGui::Text(u8"구동 관절: %zu개", runtime.GetDrivenJointCount());
        ImGui::Text(u8"최대 목표 오차: %.1f도", XMConvertToDegrees(runtime.GetMaxDriveError()));
        ImGui::Text(u8"제한에 따른 목표 보정: %.1f도", XMConvertToDegrees(runtime.GetMaxTargetClampAngle()));
        if (runtime.IsRootSupported())
        {
            ImGui::Text(u8"골반 목표 오차: %.1f cm / %.1f도", runtime.GetRootPositionError() * 100.0f,
                XMConvertToDegrees(runtime.GetRootRotationError()));
        }
        ImGui::TextUnformatted(character.CanControlMovement() ? u8"WASD: 이동 | Shift: 달리기" : u8"이동하려면 골반 지지가 필요합니다.");
    }
    ImGui::BeginDisabled(!asset);
    if (ImGui::Button(u8"가속도 PD 기본값 적용"))
    {
        PARS::PhysicsAsset candidate = *asset;
        PARS::ConfigureDefaultDrives(candidate);
        if (mesh.QueueDriveSettings(candidate, m_RagdollMessage))
        {
            m_RagdollMessage = u8"다음 물리 스텝에 가속도 PD 기본값을 적용합니다.";
        }
    }
    ImGui::BeginDisabled(!m_MeshViewer || m_MeshViewer->GetPhysicsAsset().bodies.empty());
    if (ImGui::Button(u8"에디터 드라이브 적용") && mesh.QueueDriveSettings(m_MeshViewer->GetPhysicsAsset(), m_RagdollMessage))
    {
        m_RagdollMessage = u8"다음 물리 스텝에 드라이브 설정을 적용합니다. 좌표계, 형상, 제한값은 캐릭터에 적용된 PA를 사용합니다.";
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    if (mesh.HasPendingDriveSettings())
    {
        ImGui::TextUnformatted(u8"다음 물리 스텝에 드라이브 설정을 적용합니다.");
    }
    if (character.IsRagdoll())
    {
        if (ImGui::Button(u8"종료 / 애니메이션 복귀") && character.StopRagdoll(m_RagdollMessage))
        {
            m_RagdollMessage = u8"현재 이동 목표 위치에서 애니메이션과 캐릭터 조작으로 돌아왔습니다.";
        }
        if (ImGui::Button(u8"래그돌 다시 시작"))
        {
            const PARS::PhysicsAnimationMode mode = mesh.GetPhysicsMode();
            const bool support = runtime.IsRootSupported();
            if (character.StopRagdoll(m_RagdollMessage) && character.SetPhysicsMode(mode, m_RagdollMessage) &&
                mode == PARS::PhysicsAnimationMode::ActiveRagdoll)
            {
                mesh.GetRagdoll().SetRootSupported(support, m_RagdollMessage);
            }
        }
        if (character.IsRagdoll())
        {
            if (ImGui::Button(u8"래그돌 밀기"))
            {
                mesh.GetRagdoll().AddVelocity(Vector3(1.5f, 2, 0));
            }
            ImGui::Text(u8"관절 연결점 간격: %.4f m", mesh.GetRagdoll().GetMaxAnchorError());
        }
    }
    bool paused = m_World.IsPhysicsPaused();
    if (ImGui::Checkbox(u8"월드 일시정지##Ragdoll", &paused))
    {
        m_World.SetPhysicsPaused(paused);
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!paused);
    if (ImGui::Button(u8"1/60초 진행##Ragdoll"))
    {
        m_World.RequestPhysicsStep();
    }
    ImGui::EndDisabled();
    if (!m_RagdollMessage.empty())
    {
        ImGui::TextWrapped("%s", m_RagdollMessage.c_str());
    }
}

void ModelViewer::DrawCharacterAnimationTab()
{
    if (ImGui::BeginChild("CharacterAnimationSettings"))
    {
        PARS::Character* character = GetPreviewCharacter();
        PreviewAnimInstance* animation = GetPreviewAnimation();
        const bool previewReady = m_PreviewReady && character && animation;
        const bool passiveRagdoll = character && character->GetMesh().GetPhysicsMode() == PARS::PhysicsAnimationMode::PassiveRagdoll;
        if (!previewReady)
        {
            ImGui::TextWrapped("%s", m_PreviewError.empty() ? u8"월드에 미리보기 캐릭터가 없습니다." : m_PreviewError.c_str());
        }
        else if (ImGui::CollapsingHeader(u8"애니메이션 재생", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Text(u8"재생 중: %s", ViewerLabels::Animation(animation->GetAnimationName(animation->GetCurrentAnimationIndex())));
            const PARS::CharacterMovementComponent& movement = character->GetCharacterMovement();
            ImGui::Text(u8"이동 속도 %.2f m/s | 균형 상태 %s", movement.GetGroundSpeed(),
                PARS::CharacterBalanceStateLabel(character->GetMesh().GetBalanceState()));
            ImGui::Text(u8"블렌딩: %.0f%%", animation->GetBlendAlpha() * 100.0f);
            ImGui::TextUnformatted(character->GetMesh().IsActiveRagdoll()
                    ? (character->GetMesh().GetRagdoll().UsesCharacterImpact()
                        ? u8"수평 충돌: 환경 PA / 캐릭터 몸통 캡슐" : u8"수평 충돌: PA 리지드바디")
                    : character->IsRagdoll() ? u8"수평 이동 제어: 꺼짐 (패시브 래그돌)"
                        : u8"수평 충돌: 이동 캡슐");
            ImGui::BeginDisabled(passiveRagdoll);
            if (GetPlayerController())
            {
                bool automatic = animation->IsLocomotionEnabled();
                if (ImGui::Checkbox(u8"이동에 맞춰 애니메이션 재생", &automatic))
                {
                    animation->SetLocomotionEnabled(automatic);
                }
            }
            if (!animation->IsLocomotionEnabled())
            {
                bool playing = animation->IsPlaying();
                if (ImGui::Checkbox(u8"재생", &playing))
                {
                    animation->SetPlaying(playing);
                }
                ImGui::SameLine();
                bool autoCycle = animation->IsAutoCycleEnabled();
                if (ImGui::Checkbox(u8"자동 전환", &autoCycle))
                {
                    animation->SetAutoCycleEnabled(autoCycle);
                }
                if (autoCycle)
                {
                    ImGui::Text(u8"%.1f초 후 다음 애니메이션", animation->GetTimeUntilNextAnimation());
                }
            }
            for (uint32_t i = 0; i < kPreviewCount; ++i)
            {
                if (i > 0)
                {
                    ImGui::SameLine();
                }
                if (ImGui::Button(ViewerLabels::Animation(kPreviewNames[i])))
                {
                    SelectPreview(i);
                }
            }
            ImGui::EndDisabled();
        }
#if defined(_M_X64)
        const bool showingComparison = m_Comparison && m_Comparison->IsShowingScene();
        if (ImGui::CollapsingHeader(u8"발 상태 및 디버그 표시") && ImGui::BeginTabBar("FootDebugTargets"))
        {
            if (character && ImGui::BeginTabItem(u8"플레이어"))
            {
                m_PlayerFootSoles.DrawLandingCandidateToggle();
                if (!showingComparison)
                {
                    if (PhysicsWorld* physics = m_World.GetPhysicsWorld())
                    {
                        const bool visible = physics->IsCapsuleDebugVisible();
                        if (ImGui::Button(visible ? u8"이동 캡슐 윤곽선 끄기###MovementCapsuleToggle" :
                            u8"이동 캡슐 윤곽선 켜기###MovementCapsuleToggle"))
                        {
                            physics->SetCapsuleDebugVisible(!visible);
                        }
                    }
                    if (m_ImpactTest)
                    {
                        const bool visible = m_ImpactTest->IsBodyImpactCapsuleVisible();
                        if (ImGui::Button(visible ? u8"몸통 충돌 캡슐 윤곽선 끄기###BodyImpactCapsuleToggle" :
                            u8"몸통 충돌 캡슐 윤곽선 켜기###BodyImpactCapsuleToggle"))
                        {
                            m_ImpactTest->SetBodyImpactCapsuleVisible(!visible);
                        }
                    }
                    if (ImGui::Button(m_PlayerFootDebugVisible ? u8"발 상태·디버그 끄기###PlayerFootDebugToggle" :
                        u8"발 상태·디버그 켜기###PlayerFootDebugToggle"))
                    {
                        SetPlayerFootDebugVisible(!m_PlayerFootDebugVisible);
                    }
                    if (m_PlayerFootDebugVisible)
                    {
                        DrawFootStates(character->GetMesh());
                    }
                }
                if (previewReady && m_PlayerFootSoles.IsVisible())
                {
                    m_PlayerFootSoles.DrawUI(character->GetMesh(), [this]() -> bool
                    {
                        return SaveFootDebugDisplaySettings();
                    });
                }
                ImGui::EndTabItem();
            }
            const PARS::Character* dummy = m_ImpactTest ? m_ImpactTest->GetDummy() : nullptr;
            if (dummy && ImGui::BeginTabItem(u8"더미"))
            {
                m_DummyFootSoles.DrawLandingCandidateToggle();
                if (ImGui::Button(m_ContactOverlayVisible ? u8"상단 접촉 디버그 끄기###ContactOverlayToggle" :
                    u8"상단 접촉 디버그 켜기###ContactOverlayToggle"))
                {
                    m_ContactOverlayVisible = !m_ContactOverlayVisible;
                }
                if (!showingComparison)
                {
                    if (ImGui::Button(m_ImpactTest->IsFootCandidateDebugVisible() ? u8"발 상태 표시 끄기###DummyFootStateToggle" :
                        u8"발 상태 표시 켜기###DummyFootStateToggle"))
                    {
                        m_ImpactTest->SetFootCandidateDebugVisible(!m_ImpactTest->IsFootCandidateDebugVisible());
                    }
                    ImGui::SameLine();
                    if (ImGui::Button(m_DummyFootSoles.IsVisible() ? u8"발 디버그 끄기###DummyFootDebugToggle" :
                        u8"발 디버그 켜기###DummyFootDebugToggle"))
                    {
                        m_DummyFootSoles.SetVisible(!m_DummyFootSoles.IsVisible());
                    }
                    if (m_ImpactTest->IsFootCandidateDebugVisible())
                    {
                        DrawFootStates(dummy->GetMesh());
                    }
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
            ImGui::BeginDisabled(m_FootDebugSettingsPath.empty());
            if (ImGui::Button(u8"표시 설정 저장"))
            {
                SaveFootDebugDisplaySettings();
            }
            ImGui::EndDisabled();
            ImGui::SetItemTooltip(u8"플레이어와 더미의 표시를 바꾸면 자동 저장되며 다음 실행에도 적용됩니다.");
            if (!m_FootDebugSettingsMessage.empty())
            {
                ImGui::TextWrapped("%s", m_FootDebugSettingsMessage.c_str());
            }
        }
        if (m_Comparison && ImGui::CollapsingHeader(u8"시뮬레이션 비교"))
        {
            if (ImGui::Button(u8"시뮬레이션 A 시작"))
            {
                m_Comparison->RequestLocomotionComparison(m_MeshViewer ? &m_MeshViewer->GetPhysicsAsset() : nullptr,
                    character ? character->GetMesh().GetPhysicsAsset() : nullptr);
            }
            ImGui::SameLine();
            if (ImGui::Button(u8"시뮬레이션 B 시작"))
            {
                m_Comparison->RequestLocomotionComparison(m_MeshViewer ? &m_MeshViewer->GetPhysicsAsset() : nullptr,
                    character ? character->GetMesh().GetPhysicsAsset() : nullptr, RagdollComparisonRunner::Simulation::B);
            }
            if (m_Comparison->IsShowingScene() && ImGui::Button(u8"캐릭터 조작으로 돌아가기 (WASD)"))
            {
                m_Comparison->ReturnToPlayer();
            }
        }
#endif
        if (previewReady)
        {
            DrawRagdollPanel(*character);
        }
        if (previewReady && ImGui::CollapsingHeader(u8"카메라 설정"))
        {
            ImGui::BeginDisabled(passiveRagdoll);
            if (GetPlayerController())
            {
                bool freeCamera = m_FreeCamera;
                if (ImGui::Checkbox(u8"자유 카메라 (Tab)", &freeCamera))
                {
                    SetFreeCamera(freeCamera);
                }
            }
            if (ImGui::Button(u8"카메라 초기화"))
            {
                ResetPreviewCamera();
            }
            ImGui::EndDisabled();
            if (m_SpringArm)
            {
                PARS::SpringArmComponent::Settings settings = m_SpringArm->GetSettings();
                ImGui::SetNextItemWidth(110);
                bool changed = ImGui::DragFloat(u8"기본 거리 (m)", &settings.targetArmLength, .1f, .5f, 8, "%.1f", ImGuiSliderFlags_AlwaysClamp);
                ImGui::SetNextItemWidth(110);
                changed |= ImGui::DragFloat(u8"따라오기 속도", &settings.cameraLagSpeed, .5f, 0, 30, "%.1f", ImGuiSliderFlags_AlwaysClamp);
                ImGui::SetNextItemWidth(110);
                changed |= ImGui::DragFloat(u8"거리 복원 속도", &settings.armReturnSpeed, .5f, 0, 30, "%.1f", ImGuiSliderFlags_AlwaysClamp);
                if (changed)
                {
                    m_SpringArm->SetSettings(settings);
                }
                ImGui::TextWrapped(u8"속도를 0으로 설정하면 즉시 반영합니다. 어깨 조준 시 벽이 가까우면 카메라가 앞으로 당겨집니다.");
                ImGui::Text(u8"현재 거리: %.2f m", m_SpringArm->GetCurrentArmLength());
            }
        }
#if defined(_M_X64)
        const bool hasDummyControls = m_ImpactTest && !showingComparison;
#else
        constexpr bool hasDummyControls = false;
#endif
        if ((previewReady || hasDummyControls) && ImGui::CollapsingHeader(u8"조작 안내 및 초기화"))
        {
#if defined(_M_X64)
            if (hasDummyControls)
            {
                if (ImGui::Button(u8"더미 리셋 (G)"))
                {
                    m_ImpactTest->Reset();
                }
                if (!m_ImpactTest->GetStatusMessage().empty())
                {
                    ImGui::TextWrapped("%s", m_ImpactTest->GetStatusMessage().c_str());
                }
            }
            if (previewReady && m_PhysicsDemo)
            {
                if (ImGui::Button(u8"캐릭터 초기화"))
                {
                    ResetMapCharacter();
                }
                ImGui::TextWrapped(m_FreeCamera ? u8"자유 카메라: WASD + Q/E 이동. Tab: 캐릭터 조작." : u8"캐릭터: WASD 이동, Shift 달리기. Tab: 자유 카메라.");
                ImGui::Text(u8"F: 0.1배속 / 정상 속도 전환 | 현재 %.1f배 | G: 더미 리셋", m_World.GetPhysicsTimeScale());
                ImGui::TextWrapped(u8"뷰포트를 좌클릭하면 마우스로 시점을 돌립니다. 우클릭을 누른 채 좌클릭 또는 R로 조준 발사합니다. Esc로 커서를 풀고, 다시 누르면 종료합니다. 애니메이션 버튼으로 수동 미리보기를 시작합니다.");
            }
            else if (previewReady)
#endif
            {
                ImGui::TextWrapped(u8"뷰포트를 좌클릭하면 마우스로 시점을 돌립니다. 우클릭을 누른 채 휠을 굴리면 확대·축소합니다. Esc로 커서를 풉니다.");
            }
        }
    }
    ImGui::EndChild();
}

void ModelViewer::DrawSettingsPanel()
{
    const float panelWidth = ImGui::GetMainViewport()->Size.x - m_SceneSize.x;
    if (panelWidth < 2.0f)
    {
        return;
    }
    ImGui::SetNextWindowPos(ImVec2(m_SceneOrigin.x + m_SceneSize.x, m_SceneOrigin.y));
    ImGui::SetNextWindowSize(ImVec2(panelWidth, m_SceneSize.y));
    ImGui::SetNextWindowBgAlpha(1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoDocking |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoBringToFrontOnFocus;
    const bool visible = ImGui::Begin("##ViewerSettingsPanel", nullptr, flags);
    ImGui::PopStyleVar(4);
    if (visible)
    {
#if defined(_M_X64)
        const FootDebugDisplaySettings previousFootDisplay = GetFootDebugDisplaySettings();
#endif
        const float dividerWidth = (std::min)(7.0f, panelWidth * .25f);
        ImGui::InvisibleButton("##SceneDivider", ImVec2(dividerWidth, m_SceneSize.y));
        const bool dragging = ImGui::IsItemActive();
        const bool hovered = ImGui::IsItemHovered();
        if (dragging || hovered)
        {
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        }
        if (dragging && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f))
        {
            m_SettingsPanelWidth = panelWidth - ImGui::GetIO().MouseDelta.x;
        }
        const ImGuiCol dividerColor = dragging ? ImGuiCol_SeparatorActive : hovered ? ImGuiCol_SeparatorHovered : ImGuiCol_Separator;
        ImGui::GetWindowDrawList()->AddRectFilled(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), ImGui::GetColorU32(dividerColor));

        ImGui::SameLine(0.0f, 0.0f);
        if (ImGui::BeginChild("SettingsTabs", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding,
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
        {
#if defined(_M_X64)
            if (m_PhysicsDemo && !(m_Comparison && m_Comparison->IsShowingScene()))
            {
                const bool landingPlanOnly = IsLandingPlanOnlyViewActive();
                if (ImGui::Button(landingPlanOnly ? u8"기존 디버그 표시로 돌아가기###RecoveryRegionsOnly" :
                    u8"초록·검정 영역·착지점·COM만 보기###RecoveryRegionsOnly"))
                {
                    m_ShowLandingPlanOnly = !landingPlanOnly;
                    m_MapDebugVisible = true;
                }
                ImGui::SetItemTooltip(u8"이 보기에서는 플레이어를 숨깁니다.\n노란 십자는 현재 COM, 청록색 원은 발딛기 시작 판단에 쓰는 예측 COM입니다.");
                if (m_ImpactTest)
                {
                    bool patrol = m_ImpactTest->IsPatrolEnabled();
                    if (ImGui::Checkbox(u8"더미 순찰", &patrol))
                    {
                        m_ImpactTest->SetPatrolEnabled(patrol);
                    }
                    if (ImGui::IsItemHovered())
                    {
                        ImGui::SetTooltip(u8"켜면 더미들이 순찰하고, 끄면 제자리에서 대기합니다.");
                    }
                }
            }
#endif
            if (ImGui::BeginTabBar("ViewerTabs", ImGuiTabBarFlags_FittingPolicyScroll))
            {
#if defined(_M_X64)
                if (m_PhysicsDemo && ImGui::BeginTabItem(u8"물리"))
                {
                    m_PhysicsDemo->RenderUI();
                    ImGui::EndTabItem();
                }
                if (m_PhysicsDemo && ImGui::BeginTabItem(u8"더미 충격 테스트"))
                {
                    if (m_Comparison && m_Comparison->IsShowingScene())
                    {
                        ImGui::TextWrapped(u8"캐릭터 조작 화면으로 돌아가면 더미 충격 테스트를 사용할 수 있습니다.");
                    }
                    else if (m_ImpactTest)
                    {
                        m_ImpactTest->DrawUI(GetPreviewCharacter(), [this]() -> bool
                        {
                            return SaveFootDebugDisplaySettings();
                        });
                    }
                    else
                    {
                        ImGui::TextUnformatted(u8"충격 테스트 더미가 없습니다.");
                    }
                    ImGui::EndTabItem();
                }
#endif
                if (m_PreviewMode && ImGui::BeginTabItem(u8"캐릭터 애니메이션"))
                {
                    DrawCharacterAnimationTab();
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem(u8"프로파일링"))
                {
                    if (ImGui::BeginChild("ProfilingSettings"))
                    {
                        EngineProfiling::DrawFrameTimingsPanel();
                    }
                    ImGui::EndChild();
                    ImGui::EndTabItem();
                }
                ImGui::EndTabBar();
            }
        }
        ImGui::EndChild();
#if defined(_M_X64)
        // 물리 탭과 더미 충격 테스트 탭에서 바꾼 공용 표시 항목도 함께 저장한다.
        if (!m_FootDebugSettingsPath.empty() && !(previousFootDisplay == GetFootDebugDisplaySettings()))
        {
            SaveFootDebugDisplaySettings();
        }
#endif
    }
    ImGui::End();
}

#if defined(_M_X64)
void ModelViewer::DrawMapOverlays()
{
    if (!m_PhysicsDemo || IsLandingPlanOnlyViewActive() || (m_Comparison && m_Comparison->IsShowingScene()))
    {
        return;
    }

    const ImVec2 margin = ImGui::GetStyle().WindowPadding;
    const ImVec2 topRight(m_SceneOrigin.x + m_SceneSize.x - margin.x, m_SceneOrigin.y + margin.y);
    ImGui::SetNextWindowPos(topRight, ImGuiCond_Always, ImVec2(1.0f, 0.0f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(
        (std::max)(1.0f, m_SceneSize.x - 2.0f * margin.x), (std::max)(1.0f, m_SceneSize.y - 2.0f * margin.y)));
    ImGui::SetNextWindowBgAlpha(.84f);
    constexpr ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking |
        ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoInputs;
    if (ImGui::Begin("##MapShortcuts", nullptr, flags))
    {
        ImGui::TextUnformatted(u8"조작 안내");
        ImGui::Separator();
        ImGui::BeginDisabled((m_MeshViewer && m_MeshViewer->WantsInput()) || ImGui::GetIO().WantTextInput);
        DrawMapShortcut("Shift", u8"캐릭터 달리기");
        DrawMapShortcut("F", m_World.GetPhysicsTimeScale() < 1.0f ? u8"정상 속도로 복귀" : u8"슬로우 모션 (0.1배속)");
        if (m_ImpactTest)
        {
            DrawMapShortcut("P", m_World.IsPhysicsPaused() ? u8"시뮬레이션 재개" : u8"일시정지");
            DrawMapShortcut("G", u8"더미 리셋 · 발사체 제거");
            DrawMapShortcut("T", m_ImpactTest->IsContactCheckEnabled() ? u8"다리 접촉 검사 끄기" : u8"다리 접촉 검사 켜기");
        }
        const PARS::PlayerController* player = GetPlayerController();
        if (player)
        {
            if (player->IsInputEnabled())
            {
                DrawMapShortcut(u8"우클릭 유지", m_ViewportMouseCaptured ? u8"조준" : u8"뷰포트 좌클릭 후 조준");
                if (m_ImpactTest)
                {
                    DrawMapShortcut(m_IsAiming ? u8"좌클릭 / R" : "R",
                        m_IsAiming ? u8"조준점으로 발사" : u8"더미를 향해 발사");
                }
            }
            DrawMapShortcut("Tab", m_FreeCamera ? u8"캐릭터 조작으로 전환" : u8"자유 카메라로 전환");
        }
        DrawMapShortcut(ImGui::GetKeyName(kMapDebugShortcut), m_MapDebugVisible ? u8"전체 디버그 끄기" : u8"전체 디버그 켜기");
        ImGui::EndDisabled();
        DrawMapShortcut(m_ViewportMouseCaptured ? "Esc" : u8"좌클릭",
            m_ViewportMouseCaptured ? u8"커서 풀기" : u8"마우스로 시점 조작");
    }
    const ImVec2 guideSize = ImGui::GetWindowSize();
    ImGui::End();

    if (m_MapDebugVisible && m_ContactOverlayVisible && m_ImpactTest)
    {
        // 접촉 디버그는 안내 왼쪽에 놓고, 장면이 좁으면 안내 아래에서 전체 너비로 표시한다.
        ImVec2 contactOrigin = m_SceneOrigin;
        ImVec2 contactSize = m_SceneSize;
        const float leftWidth = m_SceneSize.x - guideSize.x - margin.x;
        if (leftWidth >= guideSize.x)
        {
            contactSize.x = leftWidth;
        }
        else
        {
            const float offset = guideSize.y + margin.y;
            contactOrigin.y += offset;
            contactSize.y -= offset;
        }
        if (contactSize.y > 0.0f)
        {
            m_ImpactTest->DrawContactOverlay(contactOrigin, contactSize);
        }
    }
}
#endif

void ModelViewer::RenderUI(GraphicsContext& context)
{
#if defined(_M_X64)
    if (m_MapSelectionVisible)
    {
        DrawMapSelection();
        return;
    }
    DrawMapOverlays();
    if (m_IsAiming)
    {
        const ImVec2 center(m_SceneOrigin.x + m_SceneSize.x * .5f, m_SceneOrigin.y + m_SceneSize.y * .5f);
        ImDrawList* draw = ImGui::GetForegroundDrawList();
        draw->PushClipRect(m_SceneOrigin, ImVec2(m_SceneOrigin.x + m_SceneSize.x, m_SceneOrigin.y + m_SceneSize.y), true);
        const float scale = (std::max)(1.0f, m_SceneSize.y / 720.0f);
        const ImVec2 axes[] = {ImVec2(1, 0), ImVec2(-1, 0), ImVec2(0, 1), ImVec2(0, -1)};
        for (const ImVec2& axis : axes)
        {
            const ImVec2 start(center.x + axis.x * 5 * scale, center.y + axis.y * 5 * scale);
            const ImVec2 end(center.x + axis.x * 13 * scale, center.y + axis.y * 13 * scale);
            draw->AddLine(start, end, IM_COL32(0, 0, 0, 220), 4 * scale);
            draw->AddLine(start, end, IM_COL32(255, 255, 255, 255), 2 * scale);
        }
        draw->AddCircleFilled(center, 3 * scale, IM_COL32(0, 0, 0, 220));
        draw->AddCircleFilled(center, 1.5f * scale, IM_COL32(255, 255, 255, 255));
        draw->PopClipRect();
    }
#endif
    if (HasSettingsPanel())
    {
        if (m_PreviewMode && ImGui::BeginMainMenuBar())
        {
#if defined(_M_X64)
            if (m_PhysicsDemo && ImGui::BeginMenu(u8"맵"))
            {
                ImGui::TextDisabled("%s", PhysicsDemo::GetMapName(m_PhysicsDemo->GetMap()));
                if (ImGui::MenuItem(u8"맵 선택 화면으로"))
                {
                    m_MapError.clear();
                    m_MapSelectionVisible = true;
                }
                ImGui::EndMenu();
            }
#endif
            if (ImGui::BeginMenu(u8"창"))
            {
                ImGui::MenuItem(u8"설정 패널", "F1", &m_SettingsPanelVisible);
#if defined(_M_X64)
                if (m_PhysicsDemo)
                {
                    ImGui::MenuItem(u8"전체 디버그 표시", ImGui::GetKeyName(kMapDebugShortcut), &m_MapDebugVisible);
                }
#endif
                if (ImGui::MenuItem(u8"스켈레탈 메시 뷰어", nullptr, false, m_MeshViewer != nullptr))
                {
                    m_MeshViewer->Open();
                }
                if (ImGui::MenuItem(u8"캐릭터 메시 미리보기", nullptr, false, m_MeshViewer != nullptr))
                {
                    m_MeshViewer->OpenMeshPreview();
                }
#if defined(_M_X64)
                if (ImGui::MenuItem(u8"래그돌 비교", nullptr, false, m_Comparison != nullptr))
                {
                    m_Comparison->Open();
                }
#endif
                ImGui::EndMenu();
            }
            ImGui::EndMainMenuBar();
        }
        DrawSettingsPanel();
        if (!m_PreviewMode || m_IsAiming)
        {
            return;
        }
        if (m_MeshViewer)
        {
            const PARS::Character* character = GetPreviewCharacter();
            const bool physicsSaveAvailable = character && !m_PendingSavedPA;
#if defined(_M_X64)
            m_MeshViewer->RenderUI(context, m_Comparison != nullptr, physicsSaveAvailable);
            const SkeletalMeshViewer::ComparisonRequest comparison = m_MeshViewer->ConsumeComparisonRequest();
            if (comparison != SkeletalMeshViewer::ComparisonRequest::None && m_Comparison)
            {
                m_Comparison->RequestLocomotionComparison(&m_MeshViewer->GetPhysicsAsset(),
                    character ? character->GetMesh().GetPhysicsAsset() : nullptr,
                    comparison == SkeletalMeshViewer::ComparisonRequest::B ? RagdollComparisonRunner::Simulation::B : RagdollComparisonRunner::Simulation::A);
            }
#else
            m_MeshViewer->RenderUI(context, false, physicsSaveAvailable);
#endif
            std::string savePath;
            if (m_MeshViewer->ConsumePhysicsSaveRequest(savePath))
            {
                m_PendingSavedPA = std::make_unique<PARS::PhysicsAsset>(m_MeshViewer->GetPhysicsAsset());
                m_PendingPASavePath = std::move(savePath);
            }
        }
#if defined(_M_X64)
        if (m_Comparison)
        {
            PARS::Character* character = GetPreviewCharacter();
            m_Comparison->DrawUI(m_MeshViewer ? &m_MeshViewer->GetPhysicsAsset() : nullptr,
                character ? character->GetMesh().GetPhysicsAsset() : nullptr);
        }
#endif
        return;
    }
    static bool showWindow = true;
    static bool showDemo = false;
    static float testValue = 0.5f;
    static int clicks = 0;
    static char text[64] = u8"PARS에 오신 것을 환영합니다!";

    if (ImGui::IsKeyPressed(ImGuiKey_F1, false))
    {
        showWindow = !showWindow;
    }

    if (showWindow)
    {
        ImGui::SetNextWindowPos(ImVec2(30.0f, 80.0f), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(420.0f, 330.0f), ImGuiCond_FirstUseEver);
        if (ImGui::Begin(u8"PARS - ImGui 테스트", &showWindow))
        {
            ImGui::TextColored(ImVec4(0.4f, 0.95f, 0.65f, 1.0f), u8"Win32 + DirectX 12 연결됨");
            ImGui::Text("%.1f FPS", ImGui::GetIO().Framerate);
            ImGui::Separator();
            ImGui::SliderFloat(u8"테스트 값", &testValue, 0.0f, 1.0f);
            if (ImGui::Button(u8"클릭"))
            {
                ++clicks;
            }
            ImGui::SameLine();
            ImGui::Text(u8"%d번 클릭했습니다.", clicks);
            ImGui::InputText(u8"텍스트", text, IM_ARRAYSIZE(text));
            ImGui::Checkbox(u8"ImGui 예제 창 보기", &showDemo);
            ImGui::Separator();
            ImGui::TextWrapped(u8"제목 표시줄을 드래그하면 창이 이동합니다. F1로 패널을 숨기거나 표시합니다.");
            ImGui::TextWrapped(u8"WASD로 이동하고 Q/E로 아래·위로 움직입니다. 뷰포트를 좌클릭하면 마우스로 시점을 돌립니다. Esc로 커서를 풉니다.");
        }
        ImGui::End();
    }
    if (showDemo)
    {
        ImGui::ShowDemoWindow(&showDemo);
    }
}

void ModelViewer::RenderScene(void)
{
    GraphicsContext& gfxContext = GraphicsContext::Begin(L"Scene Render");
#if defined(_M_X64)
    if (m_MapSelectionVisible)
    {
        gfxContext.TransitionResource(g_SceneColorBuffer, D3D12_RESOURCE_STATE_RENDER_TARGET, true);
        float background[] = {.018f, .025f, .04f, 1.0f};
        gfxContext.ClearColor(g_SceneColorBuffer, background);
        gfxContext.Finish();
        return;
    }
#endif

    uint32_t FrameIndex = TemporalEffects::GetFrameIndexMod2();
    const D3D12_VIEWPORT& viewport = m_MainViewport;
    const D3D12_RECT& scissor = m_MainScissor;

    bool physicsScene = false;
    bool hasModels = Renderer::HasWorldMeshes(m_World) || !m_ModelInst.IsNull();
#if defined(_M_X64)
    const bool comparing = m_Comparison && m_Comparison->IsShowingScene();
    const bool showStandardDebug = m_MapDebugVisible && (!m_ShowLandingPlanOnly || comparing);
    if (comparing)
    {
        hasModels = Renderer::HasWorldMeshes(m_Comparison->GetWorld());
    }
    const bool gatehouse = m_PhysicsDemo && m_PhysicsDemo->GetMap() == PhysicsDemo::MapId::Gatehouse && !comparing;
    hasModels = hasModels || gatehouse;
    if (m_PhysicsDemo)
    {
        physicsScene = true;
        m_PhysicsDemo->Render(gfxContext, m_Camera, viewport, scissor, comparing);
        if (!hasModels)
        {
            if (showStandardDebug)
            {
                m_PhysicsDemo->RenderCapsules(gfxContext, m_Camera, viewport, scissor);
            }
            gfxContext.Finish();
            return;
        }
    }
#endif

    ParticleEffectManager::Update(gfxContext.GetComputeContext(), Graphics::GetFrameTime());

    if (!hasModels)
    {
#ifdef LEGACY_RENDERER
        if (m_SponzaStarted)
        {
            Sponza::RenderScene(gfxContext, m_Camera, viewport, scissor);
        }
        else
#endif
        {
            gfxContext.TransitionResource(g_SceneColorBuffer, D3D12_RESOURCE_STATE_RENDER_TARGET, true);
            gfxContext.ClearColor(g_SceneColorBuffer);
            gfxContext.Finish();
            return;
        }
    }
    else
    {
        // 전역 상수를 갱신한다.
        float costheta = cosf(g_SunOrientation);
        float sintheta = sinf(g_SunOrientation);
        float cosphi = cosf(g_SunInclination * 3.14159f * 0.5f);
        float sinphi = sinf(g_SunInclination * 3.14159f * 0.5f);

        Vector3 SunDirection = Normalize(Vector3(costheta * cosphi, sinphi, sintheta * cosphi));
        Vector3 shadowBounds = physicsScene ? Vector3(16, 10, 16) : Vector3(5000, 3000, 3000);
        Vector3 shadowCenter(0, -500.0f, 0);
#if defined(_M_X64)
        if (physicsScene)
        {
            Vector3 focus = comparing
                ? m_Comparison->GetViewCenter()
                : m_Camera.GetPosition() + m_Camera.GetForwardVec() * 4.0f;
            if (gatehouse)
            {
                // 기존 그림자 맵 하나에 광장 바닥부터 성문의 첨탑까지 넣는다.
                focus = Vector3(0.0f, 6.0f, -5.0f);
                shadowBounds = Vector3(42.0f, 48.0f, 54.0f);
            }
            // 역방향 깊이의 0은 먼 평면이므로 주시점을 그림자 볼륨의 가운데에 둔다.
            shadowCenter = focus - SunDirection * (shadowBounds.GetZ() * 0.5f);
        }
#endif
        m_SunShadowCamera.UpdateMatrix(-SunDirection, shadowCenter, shadowBounds,
            (uint32_t)g_ShadowBuffer.GetWidth(), (uint32_t)g_ShadowBuffer.GetHeight(), 16);

        GlobalConstants globals{};
        globals.ViewProjMatrix = m_Camera.GetViewProjMatrix();
        globals.SunShadowMatrix = m_SunShadowCamera.GetShadowMatrix();
        globals.CameraPos = m_Camera.GetPosition();
        globals.SunDirection = SunDirection;
        globals.SunIntensity = Vector3(Scalar(g_SunLightIntensity));
#if defined(_M_X64)
        globals.EnableJointDebugColors = showStandardDebug;
#endif
        if (physicsScene)
        {
            globals.EnableDirectionalLight = 1;
            // 직사광이 닿지 않는 얼굴과 갑옷 틈에는 환경광이 채움광으로 남는다.
            globals.IBLIntensity = 0.55f;
        }

        // 깊이 렌더링을 시작한다.
        gfxContext.TransitionResource(g_SceneDepthBuffer, D3D12_RESOURCE_STATE_DEPTH_WRITE, true);
        // 바닥과 지형의 깊이를 유지해 캐릭터를 올바르게 가리도록 한다.
        if (!physicsScene)
        {
            gfxContext.ClearDepth(g_SceneDepthBuffer);
        }

        MeshSorter sorter(MeshSorter::kDefault);
        sorter.SetCamera(m_Camera);
        sorter.SetViewport(viewport);
        sorter.SetScissor(scissor);
        sorter.SetDepthStencilTarget(g_SceneDepthBuffer);
        sorter.AddRenderTarget(g_SceneColorBuffer);

        RenderModels(sorter);

        sorter.Sort();

        {
            ScopedTimer _prof(L"Depth Pre-Pass", gfxContext);
            sorter.RenderMeshes(MeshSorter::kZPass, gfxContext, globals);
        }

        SSAO::Render(gfxContext, m_Camera);

        if (!SSAO::DebugDraw)
        {
            ScopedTimer _outerprof(L"Main Render", gfxContext);

            {
                ScopedTimer _prof(L"Sun Shadow Map", gfxContext);

                MeshSorter shadowSorter(MeshSorter::kShadows);
                shadowSorter.SetCamera(m_SunShadowCamera);
                shadowSorter.SetDepthStencilTarget(g_ShadowBuffer);

                RenderModels(shadowSorter);

                shadowSorter.Sort();
                shadowSorter.RenderMeshes(MeshSorter::kZPass, gfxContext, globals);
            }

            gfxContext.TransitionResource(g_SceneColorBuffer, D3D12_RESOURCE_STATE_RENDER_TARGET, true);
            if (!physicsScene)
            {
                gfxContext.ClearColor(g_SceneColorBuffer);
            }

            {
                ScopedTimer _prof(L"Render Color", gfxContext);

                gfxContext.TransitionResource(g_SSAOFullScreen, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
                gfxContext.TransitionResource(g_SceneDepthBuffer, D3D12_RESOURCE_STATE_DEPTH_READ);
                gfxContext.SetRenderTarget(g_SceneColorBuffer.GetRTV(), g_SceneDepthBuffer.GetDSV_DepthReadOnly());
                gfxContext.SetViewportAndScissor(viewport, scissor);

                sorter.RenderMeshes(MeshSorter::kOpaque, gfxContext, globals);
            }

            if (!physicsScene)
            {
                Renderer::DrawSkybox(gfxContext, m_Camera, viewport, scissor);
            }

            sorter.RenderMeshes(MeshSorter::kTransparent, gfxContext, globals);
        }
    }

#if defined(_M_X64)
    if (m_PhysicsDemo && !comparing)
    {
        if (showStandardDebug)
        {
            m_PhysicsDemo->RenderCapsules(gfxContext, m_Camera, viewport, scissor);
        }
        if (m_ImpactTest)
        {
            m_PhysicsDemo->RenderProjectiles(gfxContext, m_Camera, viewport, scissor, m_ImpactTest->GetProjectileVisuals());
        }
        if (m_MapDebugVisible)
        {
            std::vector<physx::PxDebugTriangle> regions;
            std::vector<physx::PxDebugLine> lines;
            if (m_ImpactTest)
            {
                m_ImpactTest->BuildDebugOverlay(m_ShowLandingPlanOnly, regions, lines);
            }
            if (const PARS::Character* player = GetPreviewCharacter())
            {
                if (m_ShowLandingPlanOnly)
                {
                    FootSoleDebug::BuildLandingPlanOverlay(player->GetMesh(), regions, lines);
                }
                else
                {
                    m_PlayerFootSoles.BuildLines(player->GetMesh(), lines);
                    m_PlayerFootSoles.BuildLandingCandidateLines(player->GetMesh(), lines);
                }
            }
            m_PhysicsDemo->RenderDebugTriangles(gfxContext, m_Camera, viewport, scissor, regions);
            m_PhysicsDemo->RenderDebugLines(gfxContext, m_Camera, viewport, scissor, lines, true);
        }
    }
#endif
    // 일부 시스템은 동적/스키닝 메시를 더 잘 추적하려고 픽셀별 속도 버퍼를 생성한다.
    // 이 경로는 물체를 정적으로 가정하고 카메라 움직임과 깊이 버퍼로 속도를 생성한다.
    // 속도 버퍼는 모든 시간적 효과와 모션 블러에 필요하다.
    MotionBlur::GenerateCameraVelocityBuffer(gfxContext, m_Camera, true);

    if (TemporalEffects::EnableTAA)
    {
        TemporalEffects::ResolveImage(gfxContext);
    }

    ParticleEffectManager::Render(gfxContext, m_Camera, g_SceneColorBuffer, g_SceneDepthBuffer, g_LinearDepth[FrameIndex]);

    // 두 효과를 함께 사용하는 방법을 마련하기 전까지는 둘 중 하나만 사용한다.
    if (DepthOfField::Enable)
    {
        DepthOfField::Render(gfxContext, m_Camera.GetNearClip(), m_Camera.GetFarClip());
    }
    else
    {
        MotionBlur::RenderObjectBlur(gfxContext, g_VelocityBuffer);
    }

    gfxContext.Finish();
}
