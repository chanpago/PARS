#include "Ragdoll.h"
#include "FramePerformance.h"
#include "PhysicsPose.h"
#include <algorithm>
#include <cmath>
#include <cctype>
#if defined(_M_X64)
#include "PhysicsWorld.h"
using namespace physx;
#endif
using namespace Math;

namespace PARS
{
    namespace
    {
        enum class ArmPart
        {
            None,
            ShoulderGirdle,
            UpperArm,
            Forearm,
            Hand
        };

        std::string LowerBoneName(const std::string& bone)
        {
            const size_t separator = bone.find_last_of(':');
            std::string name = bone.substr(separator == std::string::npos ? 0 : separator + 1);
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char value) -> char
            {
                return static_cast<char>(std::tolower(value));
            });
            return name;
        }

        ArmPart GetArmPart(const std::string& name)
        {
            if (name.find("shoulder") != std::string::npos || name.find("clavicle") != std::string::npos)
            {
                return ArmPart::ShoulderGirdle;
            }
            if (name.find("hand") != std::string::npos || name.find("wrist") != std::string::npos)
            {
                return ArmPart::Hand;
            }
            if (name.find("forearm") != std::string::npos || name.find("lowerarm") != std::string::npos ||
                name.find("elbow") != std::string::npos)
            {
                return ArmPart::Forearm;
            }
            return name.find("arm") != std::string::npos ? ArmPart::UpperArm : ArmPart::None;
        }

        bool IsSpine(const std::string& name)
        {
            return name.find("spine") != std::string::npos || name.find("chest") != std::string::npos ||
                name.find("torso") != std::string::npos || name.find("abdomen") != std::string::npos;
        }
    }

#if defined(_M_X64)
    namespace
    {
        PxQuat ToPx(Quaternion q)
        {
            DirectX::XMFLOAT4 value;
            DirectX::XMStoreFloat4(&value, q);
            return PxQuat(value.x, value.y, value.z, value.w);
        }
        float Angle(PxQuat a, PxQuat b)
        {
            return 2 * std::acos(PxClamp(PxAbs(a.dot(b)), 0.0f, 1.0f));
        }
        PxVec3 LimitMagnitude(PxVec3 v, float limit)
        {
            const float length = v.magnitude();
            return length > limit ? v * (limit / length) : v;
        }
        bool Enabled(const PhysicsAngularDrive& drive, PhysicsJointMotion motion)
        {
            return drive.enabled && motion != PhysicsJointMotion::Locked && drive.maxTorque > 0 &&
                (drive.GetStiffness() > 0 || drive.GetDamping() > 0);
        }

        bool IsPassiveArmJoint(const PhysicsConstraint& joint)
        {
            const ArmPart part = GetArmPart(LowerBoneName(joint.childBone));
            // 팔꿈치와 손목에만 적용한다. 손가락과 같은 마디 안의 보조 본은 제외한다.
            return (part == ArmPart::Forearm || part == ArmPart::Hand) && part != GetArmPart(LowerBoneName(joint.parentBone));
        }

        float GetPassiveArmViscosity(const PxRigidBody& child, const PxVec3& pivot)
        {
            // 평행축 정리로 구한 관절 기준 평균 관성에 감쇠율을 곱해 바디 크기와 질량을 반영한다.
            constexpr float dampingRate = 400.0f;
            const PxVec3 inertia = child.getMassSpaceInertiaTensor();
            const PxVec3 offset = pivot - child.getCMassLocalPose().p;
            const float inertiaTrace = inertia.x + inertia.y + inertia.z;
            const float pivotInertia = (inertiaTrace + 2.0f * child.getMass() * offset.magnitudeSquared()) / 3.0f;
            return pivotInertia * dampingRate;
        }
    }
#endif

    int Ragdoll::FindWoundJoint(size_t body, float* minimumStrength) const
    {
        if (body >= m_Asset.bodies.size())
        {
            return -1;
        }
        const std::string& bone = m_Asset.bodies[body].bone;
        const std::string name = LowerBoneName(bone);
        const ArmPart part = GetArmPart(name);
        const bool pelvis = name == "hips" || name == "pelvis";
        const bool weakensDrive = part != ArmPart::None || name.find("neck") != std::string::npos ||
            name.find("head") != std::string::npos;
        const bool leg = name.find("leg") != std::string::npos || name.find("thigh") != std::string::npos ||
            name.find("calf") != std::string::npos || name.find("shin") != std::string::npos || name.find("knee") != std::string::npos;
        const bool critical = m_Asset.bodies[body].isCriticalWound;
        if (!weakensDrive && !pelvis && !IsSpine(name) && !leg && !critical)
        {
            return -1;
        }
        if (minimumStrength)
        {
            *minimumStrength = weakensDrive ? WoundMinimumStrength : 1.0f;
        }
        int inbound = -1;
        int outbound = -1;
        for (size_t joint = 0; joint < m_Asset.constraints.size(); ++joint)
        {
            const PhysicsConstraint& constraint = m_Asset.constraints[joint];
            if (critical && outbound < 0 && constraint.parentBone == bone)
            {
                outbound = static_cast<int>(joint);
            }
            // 루트인 골반의 상처는 첫 척추 관절에 기록해 손의 접촉 시간을 추적한다.
            if (pelvis && constraint.parentBone == bone && IsSpine(LowerBoneName(constraint.childBone)))
            {
                return static_cast<int>(joint);
            }
            if (constraint.childBone == bone)
            {
                inbound = static_cast<int>(joint);
            }
            // 쇄골 형상을 맞혀도 위팔을 들어 올리는 어깨 관절에 약화를 적용한다.
            if (part == ArmPart::ShoulderGirdle && constraint.parentBone == bone &&
                GetArmPart(LowerBoneName(constraint.childBone)) == ArmPart::UpperArm)
            {
                return static_cast<int>(joint);
            }
        }
        return inbound >= 0 ? inbound : outbound;
    }

    float Ragdoll::GetJointDriveStrength(size_t jointIndex) const
    {
        const float impactScale = m_ImpactReaction.GetJointDriveScale(jointIndex) * GetWoundStrength(jointIndex);
        const std::string name = LowerBoneName(m_Asset.constraints[jointIndex].childBone);
        if (GetArmPart(name) == ArmPart::None)
        {
            return impactScale;
        }
        const float scale = name.find("left") != std::string::npos ? m_ArmDriveScales[0] :
            name.find("right") != std::string::npos ? m_ArmDriveScales[1] : 1.0f;
        const float strength = m_ArmDriveOverride >= 0 ? m_ArmDriveOverride : m_ArmDriveStrength;
        return strength * scale * impactScale;
    }

    bool Ragdoll::IsKneeFlexionReleased(const PhysicsConstraint& joint) const
    {
        if (m_KneeFlexionStiffnessEnabled)
        {
            return false;
        }
        const std::string child = LowerBoneName(joint.childBone);
        return (child == "leftleg" && LowerBoneName(joint.parentBone) == "leftupleg") ||
            (child == "rightleg" && LowerBoneName(joint.parentBone) == "rightupleg");
    }

    void Ragdoll::SetKneeFlexionStiffnessEnabled(bool enabled)
    {
        if (m_KneeFlexionStiffnessEnabled == enabled)
        {
            return;
        }
        m_KneeFlexionStiffnessEnabled = enabled;
        if (m_DrivesEnabled)
        {
            SetDrivesEnabled(true);
        }
    }

    bool Ragdoll::SetJointPdScale(float scale)
    {
        if (!std::isfinite(scale) || scale < 0.0f || scale > 1.0f)
        {
            return false;
        }
        if (m_JointPdScale != scale)
        {
            const bool passiveChanged = !m_DrivesEnabled && (m_JointPdScale == 0.0f || scale == 0.0f);
            m_JointPdScale = scale;
            if (!m_Articulation && (m_DrivesEnabled || passiveChanged))
            {
                ConfigureD6JointDrives();
            }
            else if (m_Articulation && passiveChanged)
            {
                ConfigurePassiveArticulationArms(scale == 0.0f);
            }
            if (m_DrivesEnabled)
            {
                WakeBodies();
            }
        }
        return true;
    }

    bool Ragdoll::SetArmDriveScales(const std::array<float, 2>& scales, float overrideStrength)
    {
        if (!std::isfinite(overrideStrength) ||
            (overrideStrength != -1.0f && (overrideStrength < 0 || overrideStrength > 1)))
        {
            return false;
        }
        for (float scale : scales)
        {
            if (!std::isfinite(scale) || scale < 0 || scale > 1)
            {
                return false;
            }
        }
        if (m_ArmDriveScales == scales && m_ArmDriveOverride == overrideStrength)
        {
            return true;
        }
        m_ArmDriveScales = scales;
        m_ArmDriveOverride = overrideStrength;
        if (IsActive())
        {
            // 배율 변경은 목표 회전의 이력을 끊지 않는다.
            SetDrivesEnabled(m_DrivesEnabled);
        }
        return true;
    }

    bool Ragdoll::SetArmDriveStrength(float strength)
    {
        if (!std::isfinite(strength) || strength < 0 || strength > 1)
        {
            return false;
        }
        if (m_ArmDriveStrength == strength)
        {
            return true;
        }
        m_ArmDriveStrength = strength;
        m_PreviousArticulationTargetVelocity.clear();
        if (IsActive())
        {
            SetDrivesEnabled(m_DrivesEnabled);
        }
        return true;
    }

    void Ragdoll::SetDrivesEnabled(bool enabled)
    {
        SetDrivesEnabled(enabled, nullptr);
    }

    void Ragdoll::SetDrivesEnabled(bool enabled, RagdollImpactReaction* warmupReaction)
    {
        m_DrivesEnabled = enabled && IsSimulating();
        if (!m_DrivesEnabled)
        {
            ReleaseWoundGrip();
            m_HorizontalSupportForce = physx::PxVec3(0);
            m_ImpactReaction.jointYieldTimes.clear();
            if (m_ImpactReaction.projectilePelvisYieldTime > 0)
            {
                m_ImpactReaction.projectilePelvisYieldTime = 0;
                ConfigureRootSupportDrives();
            }
        }
        else if (warmupReaction)
        {
            // 키네마틱 예열에서 이미 경과한 시간을 포함해 첫 동적 스텝의 구동 계수를 설정한다.
            m_ImpactReaction = std::move(*warmupReaction);
        }
#if defined(_M_X64)
        ConfigureD6JointDrives();
        if (m_Articulation)
        {
            // 모터 활성 여부와 관계없이 자기 충돌을 허용한다. 직접 연결된 부모·자식 링크는 PhysX가 제외한다.
            m_Articulation->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, false);
            m_Articulation->setSolverIterationCounts(32, 8);
            if (m_JointPdScale == 0.0f)
            {
                ConfigurePassiveArticulationArms(!m_DrivesEnabled);
            }
            UpdateArticulationDrives();
        }
        else
        {
            for (physx::PxRigidBody* body : m_Bodies)
            {
                body->is<PxRigidDynamic>()->setSolverIterationCounts(m_DrivesEnabled ? 32 : 16, m_DrivesEnabled ? 8 : 4);
            }
        }
        WakeBodies();
#endif
        if (!m_DrivesEnabled)
        {
            m_HasDriveTargets = false;
        }
    }

    void Ragdoll::ConfigurePassiveArticulationArms(bool passive)
    {
#if defined(_M_X64)
        // 팔꿈치와 손목의 축별 상대 회전 속도(rad/s)를 제한한다.
        constexpr float passiveSpeedLimit = 4.0f;
        constexpr float halfRangePerSecond = static_cast<float>(0.5 / PhysicsWorld::FixedDeltaTime);
        for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
        {
            if (!IsPassiveArmJoint(m_Asset.constraints[i]))
            {
                continue;
            }
            PxArticulationJointReducedCoordinate& joint = *m_ArticulationJoints[i];
            const float viscosity = passive ? GetPassiveArmViscosity(joint.getChildArticulationLink(), joint.getChildPose().p) : 0.0f;
            for (PxArticulationAxis::Enum axis : {PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2})
            {
                float speedLimit = passive ? passiveSpeedLimit : DefaultJointSpeedLimit;
                if (passive && joint.getMotion(axis) == PxArticulationMotion::eLIMITED)
                {
                    // 좁은 축은 한 스텝에 가동 범위의 절반까지만 움직여 반대쪽 한계로 튀는 것을 줄인다.
                    const PxArticulationLimit limit = joint.getLimitParams(axis);
                    speedLimit = std::min(speedLimit, (limit.high - limit.low) * halfRangePerSecond);
                }
                joint.setMaxJointVelocity(axis, speedLimit);
                joint.setFrictionParams(axis, PxJointFrictionParams(0.0f, 0.0f, viscosity));
            }
        }
#else
        (void)passive;
#endif
    }

    void Ragdoll::ConfigureD6JointDrives()
    {
#if defined(_M_X64)
        const PxD6Drive::Enum axes[] = {PxD6Drive::eTWIST, PxD6Drive::eSWING1, PxD6Drive::eSWING2};
        for (size_t i = 0; i < m_Joints.size(); ++i)
        {
            const PhysicsConstraint& data = m_Asset.constraints[i];
            const float strength = GetJointDriveStrength(i);
            const PhysicsJointMotion motions[] = {data.twist, data.swingY, data.swingZ};
            float passiveViscosity = 0.0f;
            if (!m_Articulation && !m_DrivesEnabled && m_JointPdScale == 0.0f && IsPassiveArmJoint(data))
            {
                const PxRigidBody& child = *m_Bodies[m_Asset.FindBody(data.childBone)];
                const PxVec3 pivot = m_Joints[i]->getLocalPose(PxJointActorIndex::eACTOR1).p;
                passiveViscosity = GetPassiveArmViscosity(child, pivot);
                m_Joints[i]->setDriveVelocity(PxVec3(0), PxVec3(0), false);
            }
            // SLERP는 세 축의 강성을 공유하므로 무릎 굽힘만 풀 때 같은 원본 게인을 축별로 적용한다.
            const bool releaseKneeFlexion = !m_Articulation && m_DrivesEnabled && IsKneeFlexionReleased(data);
            const bool useSlerp = data.useSlerpDrive && !releaseKneeFlexion;
            const PxD6AngularDriveConfig::Enum mode = useSlerp ? PxD6AngularDriveConfig::eSLERP : PxD6AngularDriveConfig::eSWING_TWIST;
            if (!m_Articulation && m_Joints[i]->getAngularDriveConfig() != mode)
            {
                // 두 모드의 상대 각속도 부호가 반대이므로 이미 설정한 속도 목표도 함께 변환한다.
                PxVec3 linear;
                PxVec3 angular;
                m_Joints[i]->getDriveVelocity(linear, angular);
                m_Joints[i]->setDriveVelocity(linear, -angular, false);
            }
            m_Joints[i]->setAngularDriveConfig(mode);
            for (int axis = 0; axis < (useSlerp ? 1 : 3); ++axis)
            {
                const PhysicsAngularDrive& drive = data.drives[data.useSlerpDrive ? 0 : axis];
                const bool on = !m_Articulation && m_DrivesEnabled && strength > 0 && Enabled(drive, motions[axis]);
                PxD6JointDrive motor;
                if (on)
                {
                    const float stiffness = releaseKneeFlexion && axes[axis] == PxD6Drive::eTWIST ?
                        0.0f : drive.GetStiffness() * strength * m_JointPdScale;
                    const float damping = drive.GetDamping() * std::sqrt(strength) * m_JointPdScale;
                    motor = PxD6JointDrive(stiffness, damping, drive.maxTorque * strength * m_JointPdScale, drive.useAcceleration);
                }
                else if (passiveViscosity > 0.0f && motions[axis] != PhysicsJointMotion::Locked)
                {
                    // D6에서는 강성과 목표 각속도를 0으로 두어 상대 회전에 대한 점성 저항만 만든다.
                    motor = PxD6JointDrive(0.0f, passiveViscosity, PX_MAX_F32);
                }
                m_Joints[i]->setDrive(useSlerp ? PxD6Drive::eSLERP : axes[axis], motor);
            }
        }
#endif
    }

    bool Ragdoll::ApplyDriveSettings(const PhysicsAsset& asset, std::string& error)
    {
        if (!asset.Validate(error))
        {
            return false;
        }
        if (asset.constraints.size() != m_Asset.constraints.size())
        {
            error = "Drive update requires the same joints.";
            return false;
        }
        for (size_t i = 0; i < asset.constraints.size(); ++i)
        {
            if (asset.constraints[i].parentBone != m_Asset.constraints[i].parentBone ||
                asset.constraints[i].childBone != m_Asset.constraints[i].childBone)
            {
                error = "Drive update requires matching parent/child bodies.";
                return false;
            }
        }
        PARS::PhysicsAsset candidate = m_Asset;
        for (size_t i = 0; i < asset.constraints.size(); ++i)
        {
            candidate.constraints[i].useSlerpDrive = asset.constraints[i].useSlerpDrive;
            for (int axis = 0; axis < 3; ++axis)
            {
                candidate.constraints[i].drives[axis] = asset.constraints[i].drives[axis];
            }
        }
        // 다를 수 있는 에디터 제한값 대신 현재 실행 중인 조인트의 운동 설정을 기준으로 검증한다.
        // 이 갱신에서는 의도적으로 조인트 좌표계를 교체하지 않는다.
        if (!candidate.Validate(error))
        {
            return false;
        }
        const PARS::PhysicsAsset previous = m_Asset;
        for (size_t i = 0; i < candidate.constraints.size(); ++i)
        {
            m_Asset.constraints[i].useSlerpDrive = candidate.constraints[i].useSlerpDrive;
            for (int axis = 0; axis < 3; ++axis)
            {
                m_Asset.constraints[i].drives[axis] = candidate.constraints[i].drives[axis];
            }
        }
        if (IsSimulating() && m_Asset.UsesArticulation() != UsesArticulation())
        {
            if (!RebuildSimulation(true, Vector3(kZero), error, false))
            {
                for (size_t i = 0; i < previous.constraints.size(); ++i)
                {
                    m_Asset.constraints[i].useSlerpDrive = previous.constraints[i].useSlerpDrive;
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        m_Asset.constraints[i].drives[axis] = previous.constraints[i].drives[axis];
                    }
                }
                return false;
            }
        }
        if (!PrepareStandby(error))
        {
            for (size_t i = 0; i < previous.constraints.size(); ++i)
            {
                m_Asset.constraints[i].useSlerpDrive = previous.constraints[i].useSlerpDrive;
                for (int axis = 0; axis < 3; ++axis)
                {
                    m_Asset.constraints[i].drives[axis] = previous.constraints[i].drives[axis];
                }
            }
            return false;
        }
        SetDrivesEnabled(m_DrivesEnabled);
        error.clear();
        return true;
    }

    void Ragdoll::ResetDriveTargetHistory()
    {
        m_HasDriveTargets = false;
        m_HasSupportTarget = false;
        m_PreviousArticulationTargetVelocity.clear();
    }

    bool Ragdoll::UpdateDriveTargets(const std::vector<Matrix4>& boneWorld, float deltaTime, std::string& error)
    {
        FramePerformance::Scope driveTiming(FramePerformance::Category::RagdollDrives);
        // 애니메이션 본의 월드 목표 자세를 PA 바디와 관절의 목표로 변환해 PhysX에 전달한다.
        // 실제 몸체의 움직임은 이 함수가 끝난 뒤 PhysicsWorld::Step()의 simulate()에서 계산된다.
        // IsActive()는 물리 바디가 생성되어 있는지 확인한다. 액티브 래그돌 모드 검사와는 다르다.
        if (!IsActive() || !std::isfinite(deltaTime) || deltaTime < 0)
        {
            error = "Invalid drive update.";
            return false;
        }
#if defined(_M_X64)

        // A target replacement/reset has no elapsed time. Unlike a support-weight edit,
        // it must discard old target velocities so the next step cannot invent acceleration.
        if (deltaTime == 0)
        {
            m_PreviousArticulationTargetVelocity.clear();
        }

        // [1] 본의 월드 목표 자세 -> PA 물리 바디의 월드 목표 자세
        // m_Bodies는 실제 PhysX 바디들, 아래 bodies는 이번 스텝에 계산할 목표 행렬 배열이다.
        std::vector<Matrix4> bodies;

        // reserve는 메모리만 확보한다. 각 목표 행렬은 반복문 끝의 push_back으로 추가한다.
        bodies.reserve(m_Bodies.size());

        // 골반 지지 드라이브에 전달할 목표 위치/회전. 지지 바디를 찾으면 아래에서 채운다.
        PxTransform supportedPose(PxIdentity);
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            // i는 물리 바디 번호, node는 그 바디가 연결된 모델의 본 노드 번호다.
            // 모든 본에 물리 바디가 있는 것은 아니므로 두 번호를 구분해야 한다.
            const int node = m_BoneNodes[i];
            if (node < 0 || size_t(node) >= boneWorld.size())
            {
                error = "Drive target has no matching bone.";
                return false;
            }

            // 본의 월드 행렬에서 스케일/전단을 제거하고 위치/회전으로 된 강체 좌표계를 만든다.
            // 여기에 PA의 본 기준 바디 offset/rotation을 곱해 바디의 월드 목표 자세를 구한다.
            // 예: 어깨에 있는 상완 본의 기준점에서 팔 중간에 있는 캡슐 중심으로 옮기는 변환이다.
            const Math::Matrix4 transform = PhysicsBoneFrame(boneWorld[node]) * m_Asset.bodies[i].GetLocalTransform();

            // 목표 행렬에서 월드 위치(frame.offset)와 회전(frame.rotation)을 꺼낸다.
            // PhysicsJointFrame 구조체를 사용하는 것이며, 여기서 관절을 생성하지는 않는다.
            const PARS::PhysicsJointFrame frame = PhysicsJointFrame::FromTransform(transform);

            // 목표 회전이 PhysX에서 사용할 수 있는 정상적인 쿼터니언인지 검사한다.
            if (!ToPx(Quaternion(DirectX::XMLoadFloat4(&frame.rotation))).isSane())
            {
                error = "Invalid drive target rotation.";
                return false;
            }
            // 지지 대상으로 선택한 루트 바디(현재 캐릭터의 골반)는 목표를 따로 보관한다.
            // 지지가 꺼져 있으면 m_SupportBody == -1이므로 이 분기를 건너뛴다.
            if (int(i) == m_SupportBody)
            {
                supportedPose = PxTransform(PxVec3(frame.offset.x, frame.offset.y, frame.offset.z),
                    ToPx(Quaternion(DirectX::XMLoadFloat4(&frame.rotation))));

                if (!supportedPose.isValid())
                {
                    error = "Invalid supported pelvis target.";
                    return false;
                }
            }
            // bodies[i]에는 실제 현재 자세가 아니라 애니메이션을 따라갈 바디 목표 자세가 들어간다.
            bodies.push_back(transform);
        }


        // [2] 부모/자식 바디의 목표 자세 -> 관절 좌표계에서의 목표 상대 회전
        // targets의 인덱스는 바디 번호가 아니라 PA 관절 번호다.
        std::vector<Quaternion> targets;
        targets.reserve(m_Joints.size());
        m_MaxTargetClampAngle = 0;
        for (const PARS::PhysicsConstraint& data : m_Asset.constraints)
        {
            const Math::Matrix4& a = bodies[m_Asset.FindBody(data.parentBone)];
            const Math::Matrix4& b = bodies[m_Asset.FindBody(data.childBone)];

            // a, b에 PA의 부모/자식 관절 프레임을 반영해 두 관절 프레임 사이의 회전을 구한다.
            // D6 경로는 이 함수에서 제한을 적용하고, Articulation 경로는 아래에서 별도로 제한한다.
            // Articulation이라면 EvaluateJointDriveTarget에서 부모 조인트 좌표계 기준 자식 조인트의 회전 정도를 쿼터니언으로 정규화한다.
            Math::Quaternion target = EvaluateJointDriveTarget(data, a, b, !m_Articulation);
            if (m_Articulation)
            {
                // 잠긴 축과 각 축의 허용 회전 범위를 반영해 구동 목표를 제한한다.
                target = ClampArticulationDriveTarget(data, target);
            }
            if (!ToPx(target).isSane())
            {
                error = "Non-finite joint drive target.";
                return false;
            }
            targets.push_back(target);
            // 원래 애니메이션 목표에서 얼마나 제한됐는지 진단할 최대 각도 차이를 기록한다.
            m_MaxTargetClampAngle = PxMax(m_MaxTargetClampAngle, Angle(ToPx(target), ToPx(EvaluateJointDriveTarget(data, a, b, false))));
        }


        // [3] 골반 지지 드라이브의 월드 목표 자세와 목표 속도 갱신
        if (m_SupportJoint)
        {
            // 골반은 동적 상태를 유지한다. 월드에 연결된 D6 드라이브가 힘/토크를 가하며,
            // 다른 조인트와 접촉 제약도 같은 암시적 풀이 과정에서 함께 계산한다.
            // 선형/SLERP 드라이브의 두 속도는 모두 자식 속도에서 월드 속도를 뺀 값이다.
            PxVec3 linear(0), angular(0);
            // 이전 목표와 이번 목표의 차이 / dt로 목표 선속도와 각속도를 구한다.
            // 실제 골반 속도를 읽는 단계가 아니다. 첫 목표이거나 dt가 0이면 목표 속도는 0이다.
            if (m_HasSupportTarget && deltaTime > 0)
            {
                const physx::PxTransform previous = m_SupportJoint->getDrivePosition();
                // 목표가 급변할 때 속도가 과도하게 커지지 않도록 선속도를 10 m/s로 제한한다.
                linear = LimitMagnitude((supportedPose.p - previous.p) / deltaTime, 10.0f);
                PxQuat delta = supportedPose.q * previous.q.getConjugate();

                // q와 -q는 같은 회전이다. 짧은 방향의 회전 차이를 사용하도록 부호를 맞춘다.
                if (delta.w < 0)
                {
                    delta = -delta;
                }
                PxReal angle;
                PxVec3 axis;
                delta.toRadiansAndUnitAxis(angle, axis);
                // 회전 차이를 축/각도로 풀어 목표 각속도를 구하고 20 rad/s로 제한한다.
                angular = axis * PxMin(angle / deltaTime, 20.0f);
            }
            // 동적 골반이 따라갈 목표를 설정한다. 골반을 이 위치로 순간이동시키는 호출은 아니다.
            m_SupportJoint->setDrivePosition(supportedPose);
            m_SupportJoint->setDriveVelocity(linear, angular);
            m_HasSupportTarget = true;
        }


        // [4] 관절별 목표 회전/각속도를 PhysX 드라이브에 전달
        // targets에는 각 관절의 목표 회전이 들어 있다(쿼터니언, 부모관절 기준 상대적 차이). 목표 각속도는 이전 목표와 이번 목표의 차이를 시간으로 나눠 계산한다.
        for (size_t i = 0; i < targets.size(); ++i)
        {
            const PxQuat q = ToPx(targets[i]);
            PxVec3 angular(0);
            // 이전 관절 목표가 있어야 시간 차분으로 목표 각속도를 계산할 수 있다.
            const bool history = m_HasDriveTargets && m_DriveTargets.size() == targets.size() && deltaTime > 0;
            // 목표가 바뀌었거나 실제 자세가 목표에서 멀면 잠든 물리 객체도 다시 깨운다.
            bool changed = !history || Angle(q, ToPx(m_DriveTargets[i])) > 1e-4f;
            const PARS::PhysicsConstraint& data = m_Asset.constraints[i];
            if (m_DrivesEnabled && HasEnabledAngularDrive(data))
            {
                PxRigidActor* a;
                PxRigidActor* b;
                m_Joints[i]->getActors(a, b);
                // 목표 바디 배열과 달리 여기서는 실제 물리 바디의 현재 관절 프레임을 읽는다.
                const PxQuat parent = a->getGlobalPose().q * m_Joints[i]->getLocalPose(PxJointActorIndex::eACTOR0).q;
                const PxQuat child = b->getGlobalPose().q * m_Joints[i]->getLocalPose(PxJointActorIndex::eACTOR1).q;
                // 작은 팔다리는 관성이 작아 정지된 모터 목표에서 멀리 떨어져 있어도 PhysX의 에너지 기반
                // 수면 임계값을 만족할 수 있다. 이 경우에도 목표 오차를 계속 해결하도록 한다.
                changed |= Angle(parent.getConjugate() * child, q) > .03f;
            }
            // 두 목표 회전의 차이로 추종할 각속도를 구한다. 현재 자세 오차와는 구분한다.
            if (history)
            {
                // 이 식이 나오는 이유는 생각해보면,
                // 이번목표 = delta * 이전목표 이니까(delta는 차이)
                // 이번목표 * 이전목표역회전 = delta
                // q가 이번목표 , m_DriveTargets[i]가 이전목표
                PxQuat delta = q * ToPx(m_DriveTargets[i]).getConjugate();

                // 같은 회전 변화라도, 더 짧게 도는 방향으로 각속도를 계산하려는것. 의도적으로 그런것이다.
                // 현재처럼 한 고정 스텝 동안 목표가 조금씩 변하는 상황에서는 짧은 쪽으로 계산하는게 맞다
                // w가 0보다 작으면 각도가 180도 이상이라는 뜻이므로 이때 모든 성분의 부호를 뒤집으면 같은 회전을 반대축으로 180이하만큼 도는 표현으로 바꿀 수 있다.
                // 간단히 쿼터니언에 대해 정리하자면, 어느 축을 중심으로 몇도를 회전할지를 쿼터니언의 네 성분(x,y,z,w)로 표현함.
                // 회전축이 길이 인 벡터 u = (ux, uy, uz)이고 회전각이 θ라면, 쿼터니언은 다음과 같이 표현됨:
                // x = ux * sin(θ/2), y = uy * sin(θ/2), z = uz * sin(θ/2), w = cos(θ/2)
                // 즉, xyz에는 회전축 방향을 담고, xyz의 크기와 w에 회전량을 담는 구조
                if (delta.w < 0)
                {
                    delta = -delta;
                }
                PxReal angle;
                PxVec3 axis;

                // 이전 목표와 이번 목표 사이의 회전 변화량을 쿼터니언으로 계산
                // 거기서 회전 축과 회전각을 꺼냄
                // 회전각을 경과 시간으로 나눠 xyz 성분의 목표 각속도 벡터를 만듦
                //여기서 변화량은 실제 바디가 회전한 양이 아니라, 애니메이션 목표  회전이 변한 양
                // 이걸 반으로 3축의 각속도에 대한 벡터를 angular에 저장한다
                delta.toRadiansAndUnitAxis(angle, axis);

                // 회전 차이를 축/각도로 풀어 목표 각속도를 구하고 20 rad/s로 제한한다.
                angular = axis * PxMin(angle / deltaTime, 20.0f);

                // 이 SDK의 SWING_TWIST 제약 행은 부모 속도에서 자식 속도를 뺀 값을 사용한다.
                // SLERP는 자식 속도에서 부모 속도를 뺀 값을 사용한다(ExtD6JointSolverPrep 참고).
                if (!m_Articulation && m_Joints[i]->getAngularDriveConfig() == PxD6AngularDriveConfig::eSWING_TWIST)
                {
                    angular = -angular;
                }
            }
            if (m_Articulation)
            {
                // Articulation이 사용하는 좌표계로 변환해 3축 목표 각도/각속도를 설정한다.
                // 위에서 구한 angular를 기준으로 세팅한다

                SetArticulationTarget(i, targets[i], Vector3(angular.x, angular.y, angular.z));
                if (changed)
                {
                    m_Articulation->wakeUp();
                }
            }
            // D6 경로의 관절 목표도 설정한다. Articulation 경로의 D6는 진단 좌표계용이다.
            m_Joints[i]->setDrivePosition(PxTransform(PxVec3(0), q), changed);
            const PxVec3 d6TargetVelocity = !m_DrivesEnabled && m_JointPdScale == 0.0f ? PxVec3(0) : angular;
            m_Joints[i]->setDriveVelocity(PxVec3(0), d6TargetVelocity, changed);
        }
        // 다음 고정 스텝에서 목표 각속도를 계산할 수 있도록 이번 목표를 보관한다.
        m_DriveTargets = std::move(targets);
        m_HasDriveTargets = true;



        //////////////////////////////////////////
        // 1. 각 물리 바디의 월드 목표 위치·회전 계산 → bodies 배열에 저장.
        // 2. 각 관절의 목표 상대 회전 계산·제한 → 쿼터니언으로 targets에 저장.
        // 3. 골반 지지가 켜져 있으면 → 골반 지지 드라이브에 목표 위치·회전과 목표 선속도·각속도 전달.
        // 4. 각 관절 드라이브에 목표 회전과 목표 각속도 전달 → 각속도는 이전 목표와 이번 목표의 차이로 계산한 PxVec3.
        // 단, 아티큘레이션에서는 4번 내부에서 쿼터니언과 각속도 벡터를 해당 관절 좌표계에 맞춰 변환하고, 축별 목표값으로 전달.
        //////////////////////////////////////////

        // [5] Articulation의 PD 구동 설정과 추가 보상 토크 갱신 (D6 전용 경로는 내부에서 반환)
        // 관절 PD의 강성/감쇠 등을 설정한다. 관절 PD 토크 자체는 이후 PhysX가 계산한다.
        // 드라이브와 골반 지지가 켜져 있으면 중력 + 코리올리/원심력 + 목표 가속도 관성 토크를 계산한다.
        // 관절의 추가 보상은 cache.jointForce에 넣고 applyCache로 전달한다. 관절 PD 토크와 직접 합산하지 않는다.
        // 골반 회전 PD는 이 함수 내부에서 목표 가속도에 반영하는 별도 처리가 있다.
        UpdateArticulationDrives(deltaTime);
        error.clear();
        return true;
#else
        (void)boneWorld;
        error = "Drives require x64 PhysX.";
        return false;
#endif
    }

    void Ragdoll::SetFootDrivenSupport(bool enabled)
    {
        enabled = enabled && UsesArticulation();
        if (m_FootDrivenSupport == enabled)
        {
            return;
        }
        m_FootDrivenSupport = enabled;
        m_SupportContacts = {};
        m_SupportLoads = {};
        m_HorizontalSupportForce = physx::PxVec3(0);
        m_HorizontalSupportStep = UINT64_MAX;
        ResetDriveTargetHistory();
        ConfigureRootSupportDrives();
    }

    void Ragdoll::SetSupportContacts(const std::array<RagdollSupportContact, 2>& contacts)
    {
        for (size_t side = 0; side < contacts.size(); ++side)
        {
            if (contacts[side].body != m_SupportContacts[side].body)
            {
                m_SupportLoads.ankleDriveScales[side] = 1.0f;
            }
        }
        m_SupportContacts = contacts;
    }

    void Ragdoll::SetHorizontalSupportForce(const physx::PxVec3& force)
    {
        m_HorizontalSupportForce = force.isFinite() ? physx::PxVec3(force.x, 0, force.z) : physx::PxVec3(0);
    }

    bool Ragdoll::SetRootSupported(bool supported, std::string& error)
    {
        return SetRootSupport(supported ? 1.0f : 0.0f, true, error);
    }

    bool Ragdoll::SetRootSupport(float weight, bool horizontal, std::string& error)
    {
#if defined(_M_X64)
        if (!std::isfinite(weight) || weight < 0 || weight > 1)
        {
            error = "Support weight must be finite and in [0, 1].";
            return false;
        }
        const bool supported = weight > 0;
        if (supported == IsRootSupported() && (!supported ||
            (weight == m_RootSupportWeight && horizontal == m_SupportHorizontal)))
        {
            error.clear();
            return true;
        }
        if (supported && IsRootSupported())
        {
            if (horizontal != m_SupportHorizontal)
            {
                m_PreviousArticulationTargetVelocity.clear();
                m_HasSupportTarget = false;
            }
            m_RootSupportWeight = weight;
            m_SupportHorizontal = horizontal;
            ConfigureRootSupportDrives();
            UpdateArticulationDrives();
            WakeBodies();
            error.clear();
            return true;
        }
        int root = -1;
        if (supported)
        {
            if (!IsSimulating())
            {
                error = "Support requires a simulated ragdoll.";
                return false;
            }
            for (size_t i = 0; i < m_Asset.bodies.size(); ++i)
            {
                bool child = false;
                for (const PARS::PhysicsConstraint& joint : m_Asset.constraints)
                {
                    child |= joint.childBone == m_Asset.bodies[i].bone;
                }
                if (!child)
                {
                    if (root >= 0)
                    {
                        error = "Pelvis support requires one root body.";
                        return false;
                    }
                    root = int(i);
                }
            }
            if (root < 0)
            {
                error = "PA has no root body to support.";
                return false;
            }
        }
        if (!supported)
        {
            // 드라이브를 제거해도 모든 바디의 포즈와 속도는 유지한다.
            m_SupportJoint->release();
            m_SupportJoint = nullptr;
            WakeBodies();
            m_SupportBody = -1;
            m_HasSupportTarget = false;
            m_RootSupportWeight = 0;
            m_PreviousArticulationTargetVelocity.clear();
            UpdateArticulationDrives();
            error.clear();
            return true;
        }
        physx::PxRigidBody* body = m_Bodies[root];
        physx::PxD6Joint* drive = PxD6JointCreate(body->getScene()->getPhysics(), nullptr, PxTransform(PxIdentity), body, PxTransform(PxIdentity));
        if (!drive)
        {
            error = "Could not create pelvis force/torque drive.";
            return false;
        }
        // 6개 축을 모두 자유롭게 두고 모터로 골반을 지지한다.
        // 이 런타임 조인트는 PA의 인체 관절 제약과 별개다.
        drive->setName("PelvisForceTorque");
        for (int axis = 0; axis < PxD6Axis::eCOUNT; ++axis)
        {
            drive->setMotion(PxD6Axis::Enum(axis), PxD6Motion::eFREE);
        }
        drive->setAngularDriveConfig(PxD6AngularDriveConfig::eSLERP);
        drive->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
        // 다음 애니메이션 목표가 들어올 때까지 현재 포즈를 유지한다. 지지를 다시 켤 때
        // 포즈가 갑자기 바뀌거나 유한차분 속도가 급증하는 것을 방지한다.
        drive->setDrivePosition(body->getGlobalPose());
        drive->setDriveVelocity(PxVec3(0), PxVec3(0));
        m_SupportJoint = drive;
        m_SupportBody = root;
        m_RootSupportWeight = weight;
        m_SupportHorizontal = horizontal;
        m_HasSupportTarget = false;
        m_PreviousArticulationTargetVelocity.clear();
        ConfigureRootSupportDrives();
        WakeBodies();
        UpdateArticulationDrives();
        error.clear();
        return true;
#else
        (void)weight;
        (void)horizontal;
        error = "Support requires x64 PhysX.";
        return false;
#endif
    }

    bool Ragdoll::SetPelvisHeightSupportScale(float scale)
    {
        if (!std::isfinite(scale) || scale < 0.0f || scale > 1.0f)
        {
            return false;
        }
        if (m_PelvisHeightSupportScale != scale)
        {
            m_PelvisHeightSupportScale = scale;
            if (!m_FootDrivenSupport)
            {
                ConfigureRootSupportDrives();
            }
            if (m_FootDrivenSupport || IsRootSupported())
            {
                WakeBodies();
            }
        }
        return true;
    }

    bool Ragdoll::SetPelvisRotationSupportScale(float scale)
    {
        if (!std::isfinite(scale) || scale < 0.0f || scale > 1.0f)
        {
            return false;
        }
        if (m_PelvisRotationSupportScale != scale)
        {
            m_PelvisRotationSupportScale = scale;
            if (IsRootSupported())
            {
                if (!m_Articulation || !m_DrivesEnabled)
                {
                    ConfigureRootSupportDrives();
                }
                WakeBodies();
            }
        }
        return true;
    }

    void Ragdoll::ConfigureRootSupportDrives()
    {
#if defined(_M_X64)
        if (!m_SupportJoint)
        {
            return;
        }
        float mass = 0;
        for (const physx::PxRigidBody* part : m_Bodies)
        {
            mass += part->getMass();
        }
        const float w = m_RootSupportWeight;
        // Scale gains and force capacity, never the world-space target position.
        PxD6JointDrive position(mass * PelvisLinearFrequency * PelvisLinearFrequency * w,
            2.0f * mass * PelvisLinearDampingRatio * PelvisLinearFrequency * w, mass * 60.0f * w, false);
        position.flags |= PxD6JointDriveFlag::eOUTPUT_FORCE;
        PxD6JointDrive vertical = position;
        vertical.stiffness *= m_PelvisHeightSupportScale;
        vertical.damping *= m_PelvisHeightSupportScale;
        vertical.forceLimit *= m_PelvisHeightSupportScale;
        m_SupportJoint->setDrive(PxD6Drive::eX, m_SupportHorizontal ? position : PxD6JointDrive());
        m_SupportJoint->setDrive(PxD6Drive::eY, m_FootDrivenSupport ? PxD6JointDrive() : vertical);
        m_SupportJoint->setDrive(PxD6Drive::eZ, m_SupportHorizontal ? position : PxD6JointDrive());
        // Active articulations use the coupled mass-matrix PD in UpdateArticulationDrives.
        const float rotationWeight = w * GetProjectilePelvisDriveScale() * m_PelvisRotationSupportScale;
        const PxD6JointDrive rotation = m_Articulation ? (m_DrivesEnabled ? PxD6JointDrive() :
            PxD6JointDrive(PelvisAngularFrequency * PelvisAngularFrequency * rotationWeight,
                2.0f * PelvisAngularDampingRatio * PelvisAngularFrequency * rotationWeight, PX_MAX_F32 * rotationWeight, true)) :
            PxD6JointDrive(mass * 200.0f * rotationWeight, mass * 10.0f * rotationWeight, mass * 20.0f * rotationWeight, false);
        m_SupportJoint->setDrive(PxD6Drive::eSLERP, rotation);
#endif
    }

    float Ragdoll::GetRootTargetHeight() const
    {
#if defined(_M_X64)
        if (m_SupportJoint)
        {
            return m_SupportJoint->getDrivePosition().p.y;
        }
#endif
        return float(GetPosition().GetY());
    }

    float Ragdoll::GetRootPositionError() const
    {
#if defined(_M_X64)
        if (m_SupportJoint)
        {
            const physx::PxVec3 error = m_SupportJoint->getDrivePosition().p - m_Bodies[m_SupportBody]->getGlobalPose().p;
            return m_SupportHorizontal ? error.magnitude() : PxAbs(error.y);
        }
#endif
        return 0;
    }

    Vector3 Ragdoll::GetRootSupportForce() const
    {
#if defined(_M_X64)
        if (m_SupportJoint)
        {
            PxVec3 force(0), torque(0);
            m_SupportJoint->getConstraint()->getForce(force, torque);
            return Vector3(force.x, force.y, force.z);
        }
#endif
        return Vector3(kZero);
    }

    float Ragdoll::GetRootRotationError() const
    {
#if defined(_M_X64)
        if (m_SupportJoint)
        {
            return Angle(m_SupportJoint->getDrivePosition().q, m_Bodies[m_SupportBody]->getGlobalPose().q);
        }
#endif
        return 0;
    }

    size_t Ragdoll::GetDrivenJointCount() const
    {
        size_t count = 0;
#if defined(_M_X64)
        if (m_DrivesEnabled)
        {
            for (const PARS::PhysicsConstraint& joint : m_Asset.constraints)
            {
                if (HasEnabledAngularDrive(joint))
                {
                    ++count;
                }
            }
        }
#endif
        return count;
    }

    float Ragdoll::GetMaxDriveError(size_t* worstJoint) const
    {
        float result = 0;
        if (worstJoint)
        {
            *worstJoint = 0;
        }
#if defined(_M_X64)
        if (!m_DrivesEnabled || !m_HasDriveTargets)
        {
            return result;
        }
        for (size_t i = 0; i < m_Joints.size(); ++i)
        {
            const PARS::PhysicsConstraint& data = m_Asset.constraints[i];
            if (!HasEnabledAngularDrive(data))
            {
                continue;
            }
            PxRigidActor* a;
            PxRigidActor* b;
            m_Joints[i]->getActors(a, b);
            const PxQuat parent = a->getGlobalPose().q * m_Joints[i]->getLocalPose(PxJointActorIndex::eACTOR0).q;
            const PxQuat child = b->getGlobalPose().q * m_Joints[i]->getLocalPose(PxJointActorIndex::eACTOR1).q;
            const float error = Angle(parent.getConjugate() * child, ToPx(m_DriveTargets[i]));
            if (error > result)
            {
                result = error;
                if (worstJoint)
                {
                    *worstJoint = i;
                }
            }
        }
#endif
        return result;
    }
}
