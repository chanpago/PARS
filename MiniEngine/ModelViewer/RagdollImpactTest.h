#pragma once

#include "FootSoleDebug.h"
#include "ImpactProjectile.h"
#include "PhysicsAsset.h"
#include "GameFramework/Actor.h"
#include <functional>

class Model;
class PhysicsDemo;
namespace PARS
{
    class AnimInstance;
    class World;
    class Character;
}

class RagdollImpactTest
{
public:
    using RegisterAnimations = std::function<bool(PARS::SkeletalMeshComponent&, std::string&)>;

private:
    class Dummy;

    struct Shot
    {
    public:
        physx::PxRigidDynamic* body;
        uint64_t expiresAtStep;
        uint64_t flightSampleStep;
        float radius;
        float length;
        physx::PxVec3 lastFlightVelocity;
        ImpactProjectileType type;
        bool hitProcessed = false;
    };

public:
    RagdollImpactTest(PARS::World& world, FootSoleDebug& footSoles)
        : m_World(world), m_FootSoles(footSoles)
    {
    }
    ~RagdollImpactTest();

public:
    bool Initialize(std::shared_ptr<const Model> dummyMesh, const PARS::PhysicsAsset& asset,
        const PARS::AnimInstance& motionSource, RegisterAnimations registerAnimations, bool preparePatrolGroup);
    bool ConfigureMap(const PhysicsDemo& map);
    bool Reset();
    bool SetPatrolEnabled(bool enabled);
    bool SetAutomaticSupport(bool enabled);
    bool FireFrom(const PARS::Character& player);
    bool FireAimed(const PARS::Character& player, Math::Vector3 cameraPosition, Math::Vector3 cameraDirection);
    void ClearProjectiles();
    void Update();
    void ResumeSimulation();
    void DrawUI(PARS::Character* player, const std::function<bool()>& saveFootDisplaySettings);
    void DrawContactOverlay(const ImVec2& sceneOrigin, const ImVec2& sceneSize) const;
    bool LoadImpactSettings(PARS::Character& player, const std::string& path);
    bool SaveImpactSettings(const PARS::Character& player);
    void LoadBodyImpactSettings(PARS::Character& player, const std::string& path);
    bool LoadDummySupportSettings(const std::wstring& path, bool bufferOnly = false);
    bool SaveDummySupportSettings();
    void BuildDebugOverlay(bool landingPlanOnly, std::vector<physx::PxDebugTriangle>& regions,
        std::vector<physx::PxDebugLine>& lines);

private:
    Dummy* SpawnDummy(const std::shared_ptr<const Model>& model, const PARS::AnimInstance& motionSource);
    bool PreparePatrolGroup();
    bool ResetDummy(Dummy& dummy, size_t index);
    void DestroyDummiesFrom(size_t first);
    void ClearContactCheck();
    void DrawBodyImpactUI(PARS::Character* player);
    void DrawImpactSettingsUI(PARS::Character* player);
    void DrawDummySupportSettingsUI();
    bool LoadOtherDummySupportSettings(bool bufferOnly);
    void BuildBodyImpactLines(std::vector<physx::PxDebugLine>& lines);
    bool FireAt(const PARS::Character& player, Math::Vector3 target, bool aimed = false);

public:
    void SetFootCandidateDebugVisible(bool visible);
    bool IsFootCandidateDebugVisible() const
    {
        return m_FootCandidateDebugVisible;
    }
    void SetContactCheckEnabled(bool enabled);
    bool IsContactCheckEnabled() const
    {
        return m_ContactCheckEnabled;
    }
    bool IsBodyImpactCapsuleVisible() const
    {
        return m_BodyImpactCapsuleVisible;
    }
    void SetBodyImpactCapsuleVisible(bool visible)
    {
        m_BodyImpactCapsuleVisible = visible;
    }
    void RememberPhysicsAsset(const PARS::PhysicsAsset& asset)
    {
        m_Asset = asset;
    }
    bool UsesAutomaticSupport() const
    {
        return m_AutomaticSupport;
    }
    bool SetProjectileSettings(float mass, float speed, float bodyImpulse = 0, float torqueMultiplier = 0,
        float partImpulse = 0, float radius = DefaultProjectileRadius);
    bool SetProjectileSettings(ImpactProjectileType type, const ImpactProjectileSettings& settings);
    PARS::Character* GetDummy(size_t index = 0) const;
    int GetDummyHealth(size_t index = 0) const;
    size_t GetDummyCount() const
    {
        return m_Dummies.size();
    }
    bool IsPatrolEnabled() const
    {
        return m_PatrolEnabled;
    }
    std::vector<physx::PxRigidDynamic*> GetProjectiles() const;
    std::vector<ImpactProjectileVisual> GetProjectileVisuals() const;
    float GetMaxHipsDisplacement() const
    {
        return m_MaxHipsDisplacement;
    }
    const std::string& GetStatusMessage() const
    {
        return m_Message;
    }

private:
    const ImpactProjectileSettings& GetSelectedProjectileSettings() const;
    Dummy* FindDummy(size_t index = 0) const;
    bool GetAttachmentPose(const PhysicsProjectileAttachment& hit, const physx::PxScene* scene, physx::PxTransform& pose) const;

public:
    static constexpr float DefaultProjectileRadius = ImpactProjectileSettings{}.radius;
    static constexpr int MaximumDummyHealth = 100;

private:
    Math::Vector3 m_HipsReference{Math::kZero};
    Math::Vector3 m_SpawnOrigin{3.5f, 0, -2.5f};
    Math::AffineTransform m_SpawnTransform{Math::kIdentity};
    PARS::World& m_World;
    std::vector<PARS::ActorHandle> m_Dummies;
    RegisterAnimations m_RegisterAnimations;
    PARS::PhysicsAsset m_Asset;
    FootSoleDebug& m_FootSoles;
    std::vector<Shot> m_Shots;
    std::string m_Message;
    std::string m_ImpactSettingsPath;
    std::string m_ImpactSettingsMessage;
    std::string m_BodyImpactPath;
    std::string m_BodyImpactMessage;
    std::wstring m_DummySupportSettingsPath;
    std::string m_DummySupportSettingsMessage;
    std::string m_LegContactMessage;
    std::string m_PausedLegContactMessage;
    size_t m_GroundPatrolDummyCount = 1;
    physx::PxBounds3 m_PatrolBridge = physx::PxBounds3::empty();
    uint32_t m_PreviousLegContacts = 0;
    ImpactProjectileSettings m_SphereSettings;
    ImpactProjectileSettings m_ArrowSettings = ImpactProjectileSettings::ArrowDefaults();
    float m_MaxHipsDisplacement = 0;
    ImpactProjectileType m_ProjectileType = ImpactProjectileType::Sphere;
    bool m_EditingCapsuleImpact = false;
    bool m_AutomaticSupport = true;
    bool m_BodyImpactCapsuleVisible = true;
    bool m_FootCandidateDebugVisible = true;
    bool m_ContactCheckEnabled = false;
    bool m_UsesPatrolRoutes = false;
    bool m_PatrolEnabled = false;
};
