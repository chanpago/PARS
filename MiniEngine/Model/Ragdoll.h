#pragma once
#include "PhysicsAsset.h"
#include "ImpactImpulseSettings.h"
#include <foundation/PxVec3.h>
#include <foundation/PxTransform.h>
#include <array>
#include <cstdint>
#include <memory>

class PhysicsWorld;
struct PhysicsGroundContact;
struct PhysicsCapsuleContact;
namespace physx
{
    class PxRigidBody;
    class PxRigidDynamic;
    class PxRigidActor;
    class PxD6Joint;
    class PxArticulationReducedCoordinate;
    class PxArticulationJointReducedCoordinate;
    class PxArticulationCache;
    class PxShape;
    class PxGeometryHolder;
}

namespace PARS
{
    struct RagdollBodyImpulse
    {
    public:
        size_t body = 0;
        uint64_t impactContactId = 0;
        physx::PxVec3 position{0};
        physx::PxVec3 impulse{0};
        physx::PxVec3 outwardNormal{0};
        physx::PxVec3 capsuleVelocity{0};
        physx::PxVec3 capsuleApproachVelocity{0};
        uint32_t capsuleGroup = 0;
        float capsuleTorqueMultiplier = 0;
        bool fromProjectile = false;
        bool newProjectileHit = false;
        bool fromCharacterCapsule = false;
        bool fromAnimatedCapsule = false;
        bool newCapsuleHit = false;
    };

    struct RagdollImpactResponse : public PhysicsImpactResponse
    {
    public:
        size_t body = 0;
        uint64_t contactId = 0;
        physx::PxVec3 partPosition{0};
    };

    struct RagdollImpactReaction
    {
    public:
        float GetJointDriveScale(size_t joint) const;
        bool IsYielding() const
        {
            return !jointYieldTimes.empty() || projectilePelvisYieldTime > 0;
        }

    public:
        uint64_t step = UINT64_MAX;
        uint64_t clock = UINT64_MAX;
        std::vector<float> jointYieldTimes;
        float projectilePelvisYieldTime = 0;
    };

    struct RagdollSupportContact
    {
    public:
        int body = -1;
        physx::PxVec3 position{0};
        physx::PxVec3 normal{0, 1, 0};
        float loadWeight = 1.0f; // 실제 접촉 여부와 별개로 이 발에 배정할 목표 하중의 가중치
        float maximumLoadFraction = 1.0f; // 현재 착지·하중 인계에서 이 발에 허용할 전신 체중 비율
        float measuredStanceForce = -1.0f; // 단독 지지 관절 보상에 쓸 실측 수직력(N). 음수면 예정 하중을 쓴다.
        float ankleDriveBoost = 0;
        float ankleDriveBlendTime = .08f;
        std::array<int, 3> swingNodes{{-1, -1, -1}};
        float inverseLandingTime = 0;
        bool grounded = false;
    };

    struct RagdollSupportLoads
    {
    public:
        std::array<float, 2> fractions{};
        std::array<physx::PxVec3, 2> forces{physx::PxVec3(0), physx::PxVec3(0)};
        std::array<float, 2> ankleDriveScales{1.0f, 1.0f};
    };

    // 실행 중인 PhysX 객체를 소유한다. 소속 PhysicsWorld가 종료되기 전에 파괴해야 한다.
    // 에셋 복사본은 PhysX/PVD가 참조하는 이름 문자열도 소유한다.
    class Ragdoll
    {
    private:
        struct JointWound
        {
        public:
            uint64_t hitStep = 0;
            size_t joint = 0;
            float initialStrength = 1.0f;
            float minimumStrength = 1.0f;
            float strength = 1.0f;
            float gripAge = -1.0f;
        };

    public:
        Ragdoll() = default;
        ~Ragdoll();
        Ragdoll(const Ragdoll&) = delete;

    public:
        bool Create(PhysicsWorld& world, const PhysicsAsset& asset, const std::vector<std::string>& names,
            const std::vector<Math::Matrix4>& boneWorld, Math::Vector3 velocity, std::string& error, bool simulate = true);
        void Destroy();
        void Swap(Ragdoll& other) noexcept;
        bool SetSimulating(bool simulate, Math::Vector3 velocity, std::string& error, bool inheritAnimationVelocity = false);
        // 애니메이션에서 새로 진입할 때와 달리, 드라이브 전환 시에는 동적 포즈와 속도를 유지한다.
        void SetDrivesEnabled(bool enabled);
        void SetDrivesEnabled(bool enabled, RagdollImpactReaction* warmupReaction);
        bool ApplyDriveSettings(const PhysicsAsset& asset, std::string& error);
        bool UpdateDriveTargets(const std::vector<Math::Matrix4>& boneWorld, float deltaTime, std::string& error);
        // 월드 공간의 힘/토크 드라이브로 동적 골반을 지지한다.
        // 인체 관절의 각도 드라이브와 독립적이며, simulate() 전에 갱신한다.
        bool SetRootSupported(bool supported, std::string& error);
        // 부분 지지는 회전과 선택한 위치 모터의 강도를 조절한다. 발 지지 모드의 Y 모터는 항상 꺼진다.
        // 가중치 0은 골반 보조 조인트를 제거하며 바디 위치를 순간 이동시키지 않는다.
        bool SetRootSupport(float weight, bool horizontal, std::string& error);
        // 발 지지에서는 골반 Y 모터를 끄고 지면 하중을 관절 보상 토크에 반영한다.
        void SetFootDrivenSupport(bool enabled);
        // 고정 스텝에서는 목표를 사용한다. 순간이동 시에는 일시정지/에디터 포즈도 즉시 갱신한다.
        bool UpdateKinematicPose(const std::vector<Math::Matrix4>& boneWorld, bool teleport, std::string& error);
        // 목표 생성 주체가 바뀔 때 불연속을 목표 속도/가속도로 미분하지 않는다. 실제 바디 속도는 유지한다.
        void ResetDriveTargetHistory();
        void AddVelocity(Math::Vector3 velocity);
        void ApplyExternalImpacts(const std::vector<RagdollBodyImpulse>& impacts);
        void ApplyImpactResponses(const std::vector<RagdollImpactResponse>& responses);
        void UpdateWounds(const std::vector<RagdollBodyImpulse>& impacts);
        void DriveWoundGrip(size_t joint, size_t handBody, size_t hitBody, const physx::PxTransform& palm,
            const physx::PxTransform& target, float weight, bool canHold, bool canAssist = false);
        void ReleaseWoundGrip();
        void DriveWoundSupport(size_t leadingBody, size_t supportingBody, const physx::PxTransform& palm,
            const physx::PxTransform& target, float weight);
        void ReleaseWoundSupport();
        void UpdateImpactReaction(const std::vector<RagdollBodyImpulse>& impacts, float deltaTime);
        bool AdvanceImpactReaction(RagdollImpactReaction& reaction, const std::vector<RagdollBodyImpulse>& impacts,
            float deltaTime) const;
        // 독립 동적 바디의 질량은 충돌 솔버에만 사용한다. PA의 질량과 PD 관절에는 연결하지 않는다.
        bool ConfigureCharacterCapsule(bool enabled, float mass, float radiusScale, float skin, std::string& error,
            float heightScale = 1.0f, const ImpactImpulseSettings& response = {});
        // simulate() 직전에 몸통에서 캡슐로 자세·속도를 복사한다. 반작용은 몸통에 되돌리지 않는다.
        void SyncCharacterCapsule(const physx::PxVec3& pushVelocity = physx::PxVec3(0));
        void RemoveCharacterCapsule();
        // 비교용 키네마틱 기준 더미는 접촉을 만들지 않고 원본 포즈만 따른다.
        void SetCollisionEnabled(bool enabled);
        // 실제 PA 형상과 애니메이션 목표를 스윕해 벽 너머로 이동 목표가 누적되지 않게 한다.
        Math::Vector3 ConstrainHorizontalMovement(const std::vector<Math::Matrix4>& boneWorld,
            Math::Vector3 displacement) const;

    private:
        // 활성 구성과 대기 구성은 각각 PhysX 객체를 소유하며, 하나만 씬에 등록한다.
        bool CreateConfiguration(PhysicsWorld& world, const PhysicsAsset& asset, const std::vector<std::string>& names,
            const std::vector<Math::Matrix4>& boneWorld, Math::Vector3 velocity, std::string& error, bool simulate);
        bool PrepareStandby(std::string& error);
        bool SetSceneActive(bool active, std::string& error);
        bool ResetSimulationPose(const std::vector<Math::Matrix4>& boneWorld,
            const std::vector<Math::Vector3>& linear, const std::vector<Math::Vector3>& angular, std::string& error);
        void SwapConfiguration(Ragdoll& other) noexcept;
        bool CreateArticulation(PhysicsWorld& world, const std::vector<Math::Matrix4>& boneWorld, std::string& error);
        bool RebuildSimulation(bool simulate, Math::Vector3 velocity, std::string& error, bool inheritAnimationVelocity);
        void SetArticulationVelocities(const std::vector<Math::Vector3>& linear, const std::vector<Math::Vector3>& angular);
        void UpdateArticulationDrives(float deltaTime = 0);
        void SetArticulationTarget(size_t joint, Math::Quaternion rotation, Math::Vector3 angularVelocity);
        void ConfigurePassiveArticulationArms(bool passive);
        void WakeBodies();
        void ConfigureD6JointDrives();
        void ConfigureRootSupportDrives();
        void RecordImpactReaction(RagdollImpactReaction& reaction, const std::vector<RagdollBodyImpulse>& impacts) const;
        void YieldImpactJoints(std::vector<float>& jointYieldTimes, size_t body, bool isRoot, float amount) const;
        std::vector<float> ComputeSupportGeneralizedForce();
        void InvalidateContactState(bool resetReaction = true);
        void RefreshCharacterImpactFilters(bool updateSimulationFilters = true);

    public:
        Ragdoll& operator=(const Ragdoll&) = delete;

    public:
        bool IsActive() const
        {
            return !m_Bodies.empty();
        }
        bool IsSimulating() const
        {
            return m_Simulating;
        }
        bool UsesArticulation() const
        {
            return m_Articulation != nullptr;
        }
        bool AreDrivesEnabled() const
        {
            return m_DrivesEnabled;
        }
        bool SetJointPdScale(float scale);
        float GetJointPdScale() const
        {
            return m_JointPdScale;
        }
        void SetPoseStiffnessEnabled(bool enabled);
        bool SetArmDriveStrength(float strength);
        // 좌우 팔 배율과 임시 강도를 설정한다. -1은 사용자 기본 강도를 사용한다.
        bool SetArmDriveScales(const std::array<float, 2>& scales, float overrideStrength = -1.0f);
        const std::array<float, 2>& GetArmDriveScales() const
        {
            return m_ArmDriveScales;
        }
        float GetArmDriveStrength() const
        {
            return m_ArmDriveStrength;
        }
        float GetEffectiveArmDriveStrength(size_t side) const
        {
            if (side >= m_ArmDriveScales.size())
            {
                return 0;
            }
            const float strength = m_ArmDriveOverride >= 0 ? m_ArmDriveOverride : m_ArmDriveStrength;
            return strength * m_ArmDriveScales[side];
        }
        void SetSupportContacts(const std::array<RagdollSupportContact, 2>& contacts);
        // 힘은 저장만 하며 양의 시간으로 드라이브를 갱신할 때 물리 스텝당 한 번 적용한다.
        void SetHorizontalSupportForce(const physx::PxVec3& force);
        const physx::PxVec3& GetHorizontalSupportForce() const
        {
            return m_HorizontalSupportForce;
        }
        bool UsesFootDrivenSupport() const
        {
            return m_FootDrivenSupport;
        }
        const RagdollSupportLoads& GetSupportLoads() const
        {
            return m_SupportLoads;
        }
        float GetRootSupportWeight() const
        {
            return m_RootSupportWeight;
        }
        // 다리 관절의 지지 보상과 골반 Y 모터에 공통으로 적용하는 출력 배율이다.
        bool SetPelvisHeightSupportScale(float scale);
        float GetPelvisHeightSupportScale() const
        {
            return m_PelvisHeightSupportScale;
        }
        bool SetPelvisRotationSupportScale(float scale);
        float GetPelvisRotationSupportScale() const
        {
            return m_PelvisRotationSupportScale;
        }
        bool IsRootAxisSupported(unsigned axis) const
        {
            return IsRootSupported() && axis < 6 && (axis != 1 || (!m_FootDrivenSupport && m_PelvisHeightSupportScale > 0.0f)) &&
                (m_SupportHorizontal || (axis != 0 && axis != 2)) && (axis < 3 || m_PelvisRotationSupportScale > 0.0f);
        }
        float GetRootTargetHeight() const;
        bool IsRootSupported() const
        {
            return m_SupportBody >= 0;
        }
        float GetRootPositionError() const;
        Math::Vector3 GetRootSupportForce() const;
        float GetRootRotationError() const;
        size_t GetDrivenJointCount() const;
        const std::vector<Math::Quaternion>& GetJointDriveTargets() const
        {
            return m_DriveTargets;
        }
        float GetMaxDriveError(size_t* worstJoint = nullptr) const;
        float GetMaxTargetClampAngle() const
        {
            return m_MaxTargetClampAngle;
        }
        size_t GetKinematicBodyCount() const;
        size_t GetBodyCount() const
        {
            return m_Bodies.size();
        }
        size_t GetJointCount() const
        {
            return m_Joints.size();
        }
        const std::vector<int>& GetBoneNodes() const
        {
            return m_BoneNodes;
        }
        Math::Matrix4 GetBoneWorld(size_t body) const;
        bool GetBodyPose(const std::string& bone, physx::PxTransform& pose) const;
        bool GetBodyCollisionShape(size_t body, physx::PxGeometryHolder& geometry,
            physx::PxTransform& inBone, physx::PxTransform& actualPose) const;
        Math::Vector3 GetPosition() const;
        // 실제 바디의 월드 질량중심을 질량으로 가중 평균한다. 바디가 없으면 false다.
        bool GetCenterOfMass(Math::Vector3& center, float& totalMass) const;
        // 바디 질량중심의 실제 선속도를 질량으로 가중 평균한다. 단위는 m/s다.
        bool GetCenterOfMassVelocity(Math::Vector3& velocity) const;
        bool GetBodyGroundContact(size_t body, PhysicsGroundContact& contact) const;
        bool AreBodiesInContact(size_t first, size_t second) const;
        float GetExternalImpactImpulse() const;
        const std::vector<RagdollBodyImpulse>& GetExternalImpacts() const;
        bool IsPrimaryProjectileHit(const RagdollBodyImpulse& hit, const std::vector<RagdollBodyImpulse>& impacts) const;
        // 손이 짚을 상처 관절과 해당 부위의 지속 피격 반응에 사용할 최소 구동 배율을 구한다.
        int FindWoundJoint(size_t body, float* minimumStrength = nullptr) const;
        float GetWoundStrength(size_t joint) const;
        float GetWoundGripAge(size_t joint) const;
        bool GetWoundSupportDistance(float& meters) const;
        bool IsHoldingWound() const;
        bool HasWound() const
        {
            return !m_JointWounds.empty();
        }
        const RagdollImpactReaction& GetImpactReaction() const
        {
            return m_ImpactReaction;
        }
        std::vector<RagdollImpactResponse> GetImpactResponses(const std::vector<RagdollBodyImpulse>& impacts) const;
        physx::PxVec3 GetImpactAngularVelocity(const physx::PxVec3& center, const physx::PxVec3& angularImpulse) const;
        void CaptureExternalImpacts(std::vector<RagdollBodyImpulse>& impacts) const;
        bool IsTopplingFromProjectile() const;
        bool HasApproachingImpact(float minimumDeltaVelocity, float deferCapsuleDeltaVelocity = PX_MAX_F32) const;
        int GetImpactRootBody() const;
        bool IsCharacterImpactBody(size_t body) const;
        int FindPhysicsBody(const physx::PxRigidActor* actor) const;
        physx::PxVec3 GetBodyPointVelocity(size_t body, physx::PxVec3 point) const;
        float GetImpactRootYawSpeed() const;
        float GetSupportedPelvisYawOffset() const;
        float GetCapsuleImpactYawSpeed(const physx::PxVec3& center, bool firstContactsOnly) const;
        float GetImpactRootMass() const;
        float GetCharacterCapsuleMass() const;
        void GetCharacterCapsuleContacts(std::vector<PhysicsCapsuleContact>& contacts) const;
        bool HasCharacterCapsule() const
        {
            return m_CharacterCapsuleShape != nullptr;
        }
        bool GetCharacterImpactCapsule(float radiusScale, physx::PxTransform& pose, float& radius,
            float& halfLength, physx::PxVec3& targetOffset, float heightScale = 1.0f) const;
        void SetCharacterImpactEnabled(bool enabled, uint32_t ownerGroup, bool sweepKinematicTorso = false);
        bool UsesCharacterImpact() const
        {
            return m_CharacterImpactEnabled;
        }
        uint64_t GetContactRevision() const
        {
            return m_ContactRevision;
        }
        // 소유자 태그를 설정하고 캐릭터의 PA 형상을 카메라 쿼리에서 구분한다.
        void SetQueryOwner(void* owner, bool isCharacter = false);
        // 통합 테스트와 PVD 패널에서도 사용하는 진단 정보다.
        float GetMaxAnchorError() const;
        float GetMaxAngularError(size_t* worstJoint = nullptr) const;
        float GetLowestPoint() const;
        bool IsFinite() const;

    private:
        static bool IsLowerBodyBone(const std::string& name);
        float GetPoseStiffness(float stiffness) const
        {
            return m_PoseStiffnessEnabled ? stiffness : 0.0f;
        }
        float GetJointDriveStrength(size_t jointIndex) const;
        float GetProjectilePelvisDriveScale() const;

    private:
        static constexpr float WoundMinimumStrength = .10f;
        static constexpr float WoundRecoveryTime = 1.5f;
        static constexpr float PelvisLinearFrequency = 30.0f;
        static constexpr float PelvisLinearDampingRatio = 1.0f;
        static constexpr float PelvisAngularFrequency = 16.0f;
        static constexpr float PelvisAngularDampingRatio = 1.0f;
        static constexpr float DefaultJointSpeedLimit = 20.0f;

    private:
        uint64_t m_ContactRevision = 0;
        uint64_t m_HorizontalSupportStep = UINT64_MAX;
        mutable uint64_t m_ImpactSampleStep = UINT64_MAX;
        mutable uint64_t m_ImpactSampleClock = UINT64_MAX;
        uint64_t m_WoundClock = UINT64_MAX;
        uint64_t m_LastRejectedGripStep = UINT64_MAX;
        std::vector<JointWound> m_JointWounds;
        RagdollImpactReaction m_ImpactReaction;
        mutable std::vector<RagdollBodyImpulse> m_ExternalImpacts;
        PhysicsAsset m_Asset;
        PhysicsWorld* m_World = nullptr;
        std::vector<std::string> m_BoneNames;
        void* m_QueryOwner = nullptr;
        std::vector<int> m_BoneNodes;
        std::vector<physx::PxRigidBody*> m_Bodies;
        std::vector<physx::PxD6Joint*> m_Joints;
        physx::PxArticulationReducedCoordinate* m_Articulation = nullptr;
        physx::PxArticulationCache* m_ArticulationCache = nullptr;
        std::vector<physx::PxArticulationJointReducedCoordinate*> m_ArticulationJoints;
        std::vector<unsigned> m_ArticulationDofOffsets;
        std::vector<float> m_PreviousArticulationTargetVelocity;
        physx::PxD6Joint* m_SupportJoint = nullptr;
        physx::PxD6Joint* m_WoundGrip = nullptr;
        physx::PxD6Joint* m_WoundSupport = nullptr;
        std::vector<Math::Quaternion> m_DriveTargets;
        std::vector<Math::Matrix4> m_LastKinematicTargets;
        std::vector<Math::Vector3> m_AnimatedLinearVelocity;
        std::vector<Math::Vector3> m_AnimatedAngularVelocity;
        std::unique_ptr<Ragdoll> m_Standby;
        physx::PxRigidDynamic* m_CharacterCapsuleBody = nullptr;
        physx::PxShape* m_CharacterCapsuleShape = nullptr;
        int m_ArticulationRoot = -1;
        int m_SupportBody = -1;
        float m_RootSupportWeight = 0;
        float m_PelvisHeightSupportScale = 1.0f;
        float m_PelvisRotationSupportScale = 1.0f;
        float m_JointPdScale = 1.0f;
        float m_ArmDriveStrength = 1.0f;
        float m_ArmDriveOverride = -1.0f;
        std::array<float, 2> m_ArmDriveScales{1.0f, 1.0f};
        std::array<RagdollSupportContact, 2> m_SupportContacts;
        RagdollSupportLoads m_SupportLoads;
        physx::PxVec3 m_HorizontalSupportForce{0};
        float m_MaxTargetClampAngle = 0;
        physx::PxTransform m_CapsuleRootPose{physx::PxIdentity};
        float m_CapsuleRadiusScale = 0;
        float m_CapsuleHeightScale = 0;
        float m_CapsuleSkin = 0;
        uint32_t m_CharacterImpactGroup = 0;
        uint32_t m_RejectedGripSteps = 0;
        bool m_CollisionEnabled = true;
        bool m_QueryOwnerIsCharacter = false;
        bool m_CharacterImpactEnabled = false;
        bool m_SweepKinematicTorso = false;
        bool m_Simulating = false;
        bool m_DrivesEnabled = false;
        bool m_PoseStiffnessEnabled = true;
        bool m_HasDriveTargets = false;
        bool m_HasSupportTarget = false;
        bool m_SupportHorizontal = true;
        bool m_FootDrivenSupport = false;
    };
}
