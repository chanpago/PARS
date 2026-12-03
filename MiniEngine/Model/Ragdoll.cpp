#include "Ragdoll.h"
#include <algorithm>
#include <cmath>
#if defined(_M_X64)
#include "PhysicsWorld.h"
using namespace physx;
#endif
using namespace Math;

namespace PARS
{
    void Ragdoll::SetCollisionEnabled(bool enabled)
    {
        if (!enabled)
        {
            RemoveCharacterCapsule();
        }
        if (m_CollisionEnabled != enabled)
        {
            InvalidateContactState();
        }
        m_CollisionEnabled = enabled;
#if defined(_M_X64)
        for (physx::PxRigidBody* body : m_Bodies)
        {
            std::vector<physx::PxShape*> shapes(body->getNbShapes());
            body->getShapes(shapes.data(), static_cast<physx::PxU32>(shapes.size()));
            for (physx::PxShape* shape : shapes)
            {
                shape->setFlag(physx::PxShapeFlag::eSIMULATION_SHAPE, enabled);
            }
        }
#else
        (void)enabled;
#endif
    }

#if defined(_M_X64)
    namespace
    {
        PxTransform ToPx(const Matrix4& matrix)
        {
            const PARS::PhysicsJointFrame frame = PhysicsJointFrame::FromTransform(matrix);
            const DirectX::XMFLOAT3& p = frame.offset;
            const DirectX::XMFLOAT4& q = frame.rotation;
            return PxTransform(PxVec3(p.x, p.y, p.z), PxQuat(q.x, q.y, q.z, q.w));
        }
        Matrix4 FromPx(const PxTransform& pose)
        {
            return Matrix4(OrthogonalTransform(Quaternion(XMVectorSet(pose.q.x, pose.q.y, pose.q.z, pose.q.w)),
                Vector3(pose.p.x, pose.p.y, pose.p.z)));
        }
        PxD6Motion::Enum Motion(PhysicsJointMotion motion)
        {
            return motion == PhysicsJointMotion::Locked ? PxD6Motion::eLOCKED : motion == PhysicsJointMotion::Limited ? PxD6Motion::eLIMITED
                                                                                                                      : PxD6Motion::eFREE;
        }

        class MovementQueryFilter : public PxQueryFilterCallback
        {
        public:
            MovementQueryFilter(const std::vector<PxRigidBody*>& bodies, const void* owner, bool characterImpact)
                : m_Bodies(bodies), m_Owner(owner), m_CharacterImpact(characterImpact)
            {
            }

        public:
            PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape,
                const PxRigidActor* actor, PxHitFlags&) override
            {
                return !shape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) ||
                        shape->getFlags().isSet(PxShapeFlag::eTRIGGER_SHAPE) ||
                        (m_Owner && actor->userData == m_Owner) ||
                        (m_CharacterImpact && (shape->getSimulationFilterData().word3 & PhysicsWorld::CharacterImpactFilterFlag)) ||
                        std::find(m_Bodies.begin(), m_Bodies.end(), actor) != m_Bodies.end()
                    ? PxQueryHitType::eNONE
                    : PxQueryHitType::eBLOCK;
            }
            PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit& hit,
                const PxShape*, const PxRigidActor*) override
            {
                const PxSweepHit& sweep = static_cast<const PxSweepHit&>(hit);
                // 지면 접촉은 물리 솔버에 맡기고, 벽 안쪽으로 들어가는 수평 이동만 제한한다.
                return sweep.normal.y < .70710678f && sweep.normal.dot(direction) < -1e-5f
                    ? PxQueryHitType::eBLOCK
                    : PxQueryHitType::eNONE;
            }

        public:
            PxVec3 direction{0};

        private:
            const std::vector<PxRigidBody*>& m_Bodies;
            const void* m_Owner;
            bool m_CharacterImpact;
        };
    }
#endif
    Vector3 Ragdoll::ConstrainHorizontalMovement(const std::vector<Matrix4>& boneWorld, Vector3 displacement) const
    {
#if defined(_M_X64)
        const PxVec3 requested(float(displacement.GetX()), 0, float(displacement.GetZ()));
        if (!requested.isFinite())
        {
            return Vector3(kZero);
        }
        if (!IsActive() || !m_CollisionEnabled || requested.magnitudeSquared() < 1e-12f)
        {
            return Vector3(requested.x, 0, requested.z);
        }
        std::vector<PxTransform> targets;
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            const int node = m_BoneNodes[i];
            if (node < 0 || size_t(node) >= boneWorld.size())
            {
                return Vector3(kZero);
            }
            const physx::PxTransform target = ToPx(PhysicsBoneFrame(boneWorld[node]) * m_Asset.bodies[i].GetLocalTransform());
            if (!target.isValid())
            {
                return Vector3(kZero);
            }
            targets.push_back(target);
        }
        MovementQueryFilter filter(m_Bodies, m_QueryOwner, m_CharacterImpactEnabled);
        PxVec3 moved(0), remaining = requested;
        constexpr float margin = .002f;
        for (int iteration = 0; iteration < 3 && remaining.magnitudeSquared() > 1e-12f; ++iteration)
        {
            const float distance = remaining.magnitude();
            filter.direction = remaining / distance;
            float allowed = distance;
            PxVec3 normal(0);
            for (size_t i = 0; i < m_Bodies.size(); ++i)
            {
                const physx::PxRigidBody* body = m_Bodies[i];
                physx::PxScene* scene = body->getScene();
                if (!scene)
                {
                    continue;
                }
                std::vector<PxShape*> shapes(body->getNbShapes());
                body->getShapes(shapes.data(), static_cast<PxU32>(shapes.size()));
                for (const physx::PxShape* shape : shapes)
                {
                    if (!shape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
                    {
                        continue;
                    }
                    // 실제 바디뿐 아니라 목표 형상도 검사해 바디가 막혔을 때 루트만 계속 전진하지 않게 한다.
                    for (physx::PxTransform pose : {body->getGlobalPose() * shape->getLocalPose(), targets[i] * shape->getLocalPose()})
                    {
                        pose.p += moved;
                        PxSweepBuffer hit;
                        scene->sweep(shape->getGeometry(), pose, filter.direction, distance + margin, hit,
                            PxHitFlag::eDEFAULT | PxHitFlag::eMTD,
                            PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::ePOSTFILTER), &filter);
                        if (hit.hasBlock && hit.block.distance - margin < allowed)
                        {
                            allowed = PxMax(0.0f, hit.block.distance - margin);
                            normal = hit.block.normal;
                        }
                    }
                }
            }
            const PxVec3 travel = filter.direction * allowed;
            moved += travel;
            remaining -= travel;
            normal.y = 0;
            if (normal.normalize() < 1e-6f)
            {
                break;
            }
            remaining -= normal * PxMin(0.0f, remaining.dot(normal));
        }
        return Vector3(moved.x, 0, moved.z);
#else
        (void)boneWorld;
        return displacement;
#endif
    }

    Ragdoll::~Ragdoll()
    {
        Destroy();
    }
    void Ragdoll::Destroy()
    {
        ReleaseWoundGrip();
        RemoveCharacterCapsule();
        InvalidateContactState();
        m_JointWounds.clear();
        m_WoundClock = UINT64_MAX;
        m_Standby.reset();
#if defined(_M_X64)
        if (m_SupportJoint)
        {
            m_SupportJoint->release();
        }
        for (physx::PxD6Joint* joint : m_Joints)
        {
            joint->release();
        }
        if (m_ArticulationCache)
        {
            m_ArticulationCache->release();
        }
        if (m_Articulation)
        {
            m_Articulation->release();
        }
        else
        {
            for (physx::PxRigidBody* body : m_Bodies)
            {
                body->release();
            }
        }
#endif
        m_Articulation = nullptr;
        m_ArticulationCache = nullptr;
        m_ArticulationJoints.clear();
        m_ArticulationDofOffsets.clear();
        m_PreviousArticulationTargetVelocity.clear();
        m_ArticulationRoot = -1;
        m_World = nullptr;
        m_BoneNames.clear();
        m_QueryOwner = nullptr;
        m_QueryOwnerIsCharacter = false;
        m_CollisionEnabled = true;
        m_CharacterImpactEnabled = false;
        m_SweepKinematicTorso = false;
        m_CharacterImpactGroup = 0;
        m_Joints.clear();
        m_Bodies.clear();
        m_BoneNodes.clear();
        m_Asset = {};
        m_Simulating = false;
        m_DrivesEnabled = m_HasDriveTargets = false;
        m_SupportBody = -1;
        m_MaxTargetClampAngle = 0;
        m_SupportJoint = nullptr;
        m_HasSupportTarget = false;
        m_SupportHorizontal = true;
        m_RootSupportWeight = 0;
        m_PelvisHeightSupportScale = 1.0f;
        m_PelvisRotationSupportScale = 1.0f;
        m_JointPdScale = 1.0f;
        m_KneeFlexionStiffnessEnabled = true;
        m_FootDrivenSupport = false;
        m_SupportContacts = {};
        m_SupportLoads = {};
        m_DriveTargets.clear();
        m_LastKinematicTargets.clear();
        m_AnimatedLinearVelocity.clear();
        m_AnimatedAngularVelocity.clear();
    }

    void Ragdoll::Swap(Ragdoll& other) noexcept
    {
        SwapConfiguration(other);
        m_Standby.swap(other.m_Standby);
        m_JointWounds.swap(other.m_JointWounds);
        std::swap(m_WoundClock, other.m_WoundClock);
    }

    void Ragdoll::SwapConfiguration(Ragdoll& other) noexcept
    {
        ReleaseWoundGrip();
        other.ReleaseWoundGrip();
        // 이 객체를 읽던 발 접촉 이력은 바디 구성이 바뀔 때 이어받지 않는다.
        InvalidateContactState();
        other.InvalidateContactState();
        // 벡터 저장 공간을 교환해 PhysX/PVD가 보관 중인 이름 포인터를 유지한다.
        m_Asset.bodies.swap(other.m_Asset.bodies);
        m_Asset.constraints.swap(other.m_Asset.constraints);
        m_BoneNodes.swap(other.m_BoneNodes);
        m_Bodies.swap(other.m_Bodies);
        m_Joints.swap(other.m_Joints);
        std::swap(m_World, other.m_World);
        m_BoneNames.swap(other.m_BoneNames);
        std::swap(m_QueryOwner, other.m_QueryOwner);
        std::swap(m_QueryOwnerIsCharacter, other.m_QueryOwnerIsCharacter);
        std::swap(m_CollisionEnabled, other.m_CollisionEnabled);
        std::swap(m_CharacterImpactEnabled, other.m_CharacterImpactEnabled);
        std::swap(m_SweepKinematicTorso, other.m_SweepKinematicTorso);
        std::swap(m_CharacterImpactGroup, other.m_CharacterImpactGroup);
        std::swap(m_CharacterCapsuleBody, other.m_CharacterCapsuleBody);
        std::swap(m_CharacterCapsuleShape, other.m_CharacterCapsuleShape);
        std::swap(m_CapsuleRootPose, other.m_CapsuleRootPose);
        std::swap(m_CapsuleRadiusScale, other.m_CapsuleRadiusScale);
        std::swap(m_CapsuleHeightScale, other.m_CapsuleHeightScale);
        std::swap(m_CapsuleSkin, other.m_CapsuleSkin);
        std::swap(m_Articulation, other.m_Articulation);
        std::swap(m_ArticulationCache, other.m_ArticulationCache);
        m_ArticulationJoints.swap(other.m_ArticulationJoints);
        m_ArticulationDofOffsets.swap(other.m_ArticulationDofOffsets);
        m_PreviousArticulationTargetVelocity.swap(other.m_PreviousArticulationTargetVelocity);
        std::swap(m_ArticulationRoot, other.m_ArticulationRoot);
        std::swap(m_Simulating, other.m_Simulating);
        std::swap(m_DrivesEnabled, other.m_DrivesEnabled);
        std::swap(m_HasDriveTargets, other.m_HasDriveTargets);
        std::swap(m_SupportBody, other.m_SupportBody);
        std::swap(m_MaxTargetClampAngle, other.m_MaxTargetClampAngle);
        std::swap(m_SupportJoint, other.m_SupportJoint);
        std::swap(m_HasSupportTarget, other.m_HasSupportTarget);
        std::swap(m_SupportHorizontal, other.m_SupportHorizontal);
        std::swap(m_RootSupportWeight, other.m_RootSupportWeight);
        std::swap(m_PelvisHeightSupportScale, other.m_PelvisHeightSupportScale);
        std::swap(m_PelvisRotationSupportScale, other.m_PelvisRotationSupportScale);
        std::swap(m_JointPdScale, other.m_JointPdScale);
        std::swap(m_KneeFlexionStiffnessEnabled, other.m_KneeFlexionStiffnessEnabled);
        std::swap(m_ArmDriveStrength, other.m_ArmDriveStrength);
        std::swap(m_ArmDriveOverride, other.m_ArmDriveOverride);
        std::swap(m_ArmDriveScales, other.m_ArmDriveScales);
        std::swap(m_FootDrivenSupport, other.m_FootDrivenSupport);
        std::swap(m_SupportContacts, other.m_SupportContacts);
        std::swap(m_SupportLoads, other.m_SupportLoads);
        m_DriveTargets.swap(other.m_DriveTargets);
        m_LastKinematicTargets.swap(other.m_LastKinematicTargets);
        m_AnimatedLinearVelocity.swap(other.m_AnimatedLinearVelocity);
        m_AnimatedAngularVelocity.swap(other.m_AnimatedAngularVelocity);
    }

    bool Ragdoll::Create(PhysicsWorld& world, const PhysicsAsset& asset, const std::vector<std::string>& names,
        const std::vector<Matrix4>& boneWorld, Vector3 velocity, std::string& error, bool simulate)
    {
        if (!CreateConfiguration(world, asset, names, boneWorld, velocity, error, simulate))
        {
            return false;
        }
        if (!PrepareStandby(error))
        {
            Destroy();
            return false;
        }
        return true;
    }

    bool Ragdoll::CreateConfiguration(PhysicsWorld& world, const PhysicsAsset& asset, const std::vector<std::string>& names,
        const std::vector<Matrix4>& boneWorld, Vector3 velocity, std::string& error, bool simulate)
    {
        if (IsActive())
        {
            error = "Stop the existing ragdoll before recreating it.";
            return false;
        }
        if (!asset.ValidateSkeleton(names, error))
        {
            return false;
        }
        if (asset.bodies.empty() || names.size() != boneWorld.size())
        {
            error = "Ragdoll needs bodies and a matching skeleton pose.";
            return false;
        }
#if defined(_M_X64)
        if (!world.IsInitialized())
        {
            error = "The world has no physics scene.";
            return false;
        }
        const PxVec3 initialVelocity(float(velocity.GetX()), float(velocity.GetY()), float(velocity.GetZ()));
        if (!initialVelocity.isFinite())
        {
            error = "Invalid initial velocity.";
            return false;
        }
        m_Asset = asset;
        m_World = &world;
        m_BoneNames = names;
        if (simulate && asset.UsesArticulation())
        {
            if (!CreateArticulation(world, boneWorld, error))
            {
                Destroy();
                return false;
            }
        }
        else
        {
            for (const PARS::PhysicsBody& body : m_Asset.bodies)
            {
                const int node = static_cast<int>(std::find(names.begin(), names.end(), body.bone) - names.begin());
                const PxTransform transform = ToPx(PhysicsBoneFrame(boneWorld[node]) * body.GetLocalTransform());
                PxGeometryHolder geometry;
                switch (body.shape)
                {
                case PhysicsShapeType::Capsule:
                    geometry.storeAny(PxCapsuleGeometry(body.radius, body.halfLength));
                    break;
                case PhysicsShapeType::Sphere:
                    geometry.storeAny(PxSphereGeometry(body.radius));
                    break;
                case PhysicsShapeType::Box:
                    geometry.storeAny(PxBoxGeometry(body.halfExtents.x, body.halfExtents.y, body.halfExtents.z));
                    break;
                }
                physx::PxRigidDynamic* actor = world.CreateDynamicBody(transform, geometry.any(), body.mass, body.bone.c_str(), body.material);
                if (!actor)
                {
                    error = "Could not create ragdoll body: " + body.bone;
                    Destroy();
                    return false;
                }
                // 관절을 더 단단하게 유지하도록 참고 구현의 4/1보다 반복 횟수를 적당히 높인다.
                // CreateDynamicBody의 32/8 설정을 명시적으로 덮어쓰되, Debug의 고정 스텝 시뮬레이션을
                // 지연시켰던 이전의 128/32보다는 낮게 유지한다.
                actor->setSolverIterationCounts(16, 4);
                actor->setLinearVelocity(initialVelocity);
                m_Bodies.push_back(actor);
                m_BoneNodes.push_back(node);
            }
        }
        for (const PARS::PhysicsConstraint& data : m_Asset.constraints)
        {
            physx::PxD6Joint* joint = world.CreateJoint(*m_Bodies[asset.FindBody(data.parentBone)], ToPx(data.parentFrame.GetTransform()),
                *m_Bodies[asset.FindBody(data.childBone)], ToPx(data.childFrame.GetTransform()));
            if (!joint)
            {
                error = "Could not create ragdoll joint.";
                Destroy();
                return false;
            }
            m_Joints.push_back(joint);
            joint->setName(data.childBone.c_str());
            joint->setAngularDriveConfig(PxD6AngularDriveConfig::eSWING_TWIST);
            joint->setConstraintFlag(PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
            // Articulation에서는 연결과 제한을 내부 관절이 담당하며 D6는 진단 좌표계만 보관한다.
            const physx::PxD6Motion::Enum translation = m_Articulation ? PxD6Motion::eFREE : PxD6Motion::eLOCKED;
            joint->setMotion(PxD6Axis::eX, translation);
            joint->setMotion(PxD6Axis::eY, translation);
            joint->setMotion(PxD6Axis::eZ, translation);
            joint->setMotion(PxD6Axis::eTWIST, Motion(data.twist));
            joint->setMotion(PxD6Axis::eSWING1, Motion(data.swingY));
            joint->setMotion(PxD6Axis::eSWING2, Motion(data.swingZ));
            joint->setTwistLimit(PxJointAngularLimitPair(data.twistMin, data.twistMax));
            if (!data.HasAsymmetricSwingZLimit())
            {
                const float swingZHalfRange = (data.swingZMax - data.swingZMin) * .5f;
                joint->setSwingLimit(PxJointLimitCone(data.swingYLimit, swingZHalfRange));
            }
            if (data.HasAsymmetricSwingZLimit() ||
                (data.swingY == PhysicsJointMotion::Limited && data.swingZ == PhysicsJointMotion::Limited))
            {
                // 비대칭 Z는 축별 최소·최대 경계를 사용한다.
                // 대칭인 기존 PA는 원뿔과 바깥쪽 보조 경계를 함께 유지한다.
                joint->setPyramidSwingLimit(PxJointLimitPyramid(
                    -data.swingYLimit, data.swingYLimit, data.swingZMin, data.swingZMax));
            }
            joint->setConstraintFlag(PxConstraintFlag::eCOLLISION_ENABLED, data.enableCollision);
            joint->setConstraintFlag(PxConstraintFlag::eVISUALIZATION, true);
            if (m_Articulation)
            {
                // 편집/진단용 좌표계만 남긴다. 같은 링크 사이를 두 솔버 제약으로 중복 연결하지 않는다.
                joint->setConstraintFlag(PxConstraintFlag::eDISABLE_CONSTRAINT, true);
            }
        }
        if (m_Articulation)
        {
            m_Articulation->setRootLinearVelocity(initialVelocity);
            m_Articulation->updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
            m_Simulating = true;
            error.clear();
            return true;
        }
        return SetSimulating(simulate, velocity, error);
#else
        (void)world;
        (void)velocity;
        (void)simulate;
        error = "Ragdoll requires an x64 PhysX build.";
        return false;
#endif
    }

    bool Ragdoll::SetSimulating(bool simulate, Vector3 velocity, std::string& error, bool inheritAnimationVelocity)
    {
        if (!IsActive())
        {
            error = "No PA bodies are registered.";
            return false;
        }
#if defined(_M_X64)
        if (m_Articulation)
        {
            if (simulate)
            {
                error.clear();
                return true;
            }
            return RebuildSimulation(false, velocity, error, inheritAnimationVelocity);
        }
        if (simulate && m_Asset.UsesArticulation())
        {
            return RebuildSimulation(true, velocity, error, inheritAnimationVelocity);
        }
        const PxVec3 initialVelocity(float(velocity.GetX()), float(velocity.GetY()), float(velocity.GetZ()));
        if (!initialVelocity.isFinite())
        {
            error = "Invalid initial velocity.";
            return false;
        }
        if (m_Simulating != simulate)
        {
            InvalidateContactState();
        }
        if (!simulate)
        {
            SetDrivesEnabled(false);
            SetRootSupported(false, error);
            m_LastKinematicTargets.clear();
            m_AnimatedLinearVelocity.clear();
            m_AnimatedAngularVelocity.clear();
        }
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            physx::PxRigidDynamic* body = m_Bodies[i]->is<PxRigidDynamic>();
            body->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, !simulate);
            // 키네마틱 몸통도 다른 캐릭터의 충돌 캡슐 스윕이 찾을 수 있어야 한다.
            PxShape* shape = nullptr;
            body->getShapes(&shape, 1);
            if (shape)
            {
                const bool impactTarget = (shape->getSimulationFilterData().word3 & PhysicsWorld::CharacterImpactTargetFilterFlag) != 0;
                shape->setFlag(PxShapeFlag::eSCENE_QUERY_SHAPE, simulate || (m_SweepKinematicTorso && impactTarget));
            }
            if (simulate)
            {
                physx::PxVec3 (*const toPx)(Math::Vector3) = [](Vector3 v) -> physx::PxVec3
                {
                    return PxVec3(float(v.GetX()), float(v.GetY()), float(v.GetZ()));
                };
                body->setLinearVelocity(inheritAnimationVelocity && m_AnimatedLinearVelocity.size() == m_Bodies.size() ? toPx(m_AnimatedLinearVelocity[i]) : initialVelocity);
                body->setAngularVelocity(inheritAnimationVelocity && m_AnimatedAngularVelocity.size() == m_Bodies.size() ? toPx(m_AnimatedAngularVelocity[i]) : PxVec3(0));
                body->wakeUp();
            }
        }
        m_Simulating = simulate;
        error.clear();
        return true;
#else
        (void)simulate;
        (void)velocity;
        (void)inheritAnimationVelocity;
        error = "Ragdoll requires an x64 PhysX build.";
        return false;
#endif
    }

    bool Ragdoll::UpdateKinematicPose(const std::vector<Matrix4>& boneWorld, bool teleport, std::string& error)
    {
        if (!IsActive() || IsSimulating())
        {
            error = "PA bodies are not kinematic.";
            return false;
        }
#if defined(_M_X64)
        std::vector<PxTransform> poses;
        poses.reserve(m_Bodies.size());
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            const int node = m_BoneNodes[i];
            if (node < 0 || size_t(node) >= boneWorld.size())
            {
                error = "Invalid animated PA bone index.";
                return false;
            }
            const physx::PxTransform pose = ToPx(PhysicsBoneFrame(boneWorld[node]) * m_Asset.bodies[i].GetLocalTransform());
            if (!pose.isValid())
            {
                error = "Invalid animated PA transform.";
                return false;
            }
            poses.push_back(pose);
        }
        bool poseChanged = false;
        if (teleport)
        {
            for (size_t i = 0; i < poses.size(); ++i)
            {
                const PxTransform current = m_Bodies[i]->getGlobalPose();
                if ((poses[i].p - current.p).magnitudeSquared() > 1e-8f || PxAbs(poses[i].q.dot(current.q)) < .999999f)
                {
                    poseChanged = true;
                    InvalidateContactState();
                    break;
                }
            }
        }
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            if (teleport && m_LastKinematicTargets.size() == m_Bodies.size())
            {
                const physx::PxTransform previous = ToPx(m_LastKinematicTargets[i]);
                // 순간이동이나 클립 초기화 시에는 유한차분으로 구한 속도를 무효화한다.
                // 일반적인 틱 이후에 같은 포즈를 갱신할 때는 해당 속도를 보존한다.
                if ((poses[i].p - previous.p).magnitudeSquared() > 1e-8f || PxAbs(poses[i].q.dot(previous.q)) < .999999f)
                {
                    m_AnimatedLinearVelocity.clear();
                    m_AnimatedAngularVelocity.clear();
                }
            }
            if (!teleport && m_LastKinematicTargets.size() == m_Bodies.size())
            {
                const physx::PxTransform previous = ToPx(m_LastKinematicTargets[i]);
                const PxVec3 linear = (poses[i].p - previous.p) / float(PhysicsWorld::FixedDeltaTime);
                PxQuat delta = poses[i].q * previous.q.getConjugate();
                if (delta.w < 0)
                {
                    delta = -delta;
                }
                PxReal angle;
                PxVec3 axis;
                delta.toRadiansAndUnitAxis(angle, axis);
                m_AnimatedLinearVelocity.resize(m_Bodies.size());
                m_AnimatedAngularVelocity.resize(m_Bodies.size());
                m_AnimatedLinearVelocity[i] = Vector3(linear.x, linear.y, linear.z);
                const physx::PxVec3 angular = axis * PxMin(angle / float(PhysicsWorld::FixedDeltaTime), 20.0f);
                m_AnimatedAngularVelocity[i] = Vector3(angular.x, angular.y, angular.z);
            }
            if (teleport)
            {
                m_Bodies[i]->setGlobalPose(poses[i]);
            }
            m_Bodies[i]->is<PxRigidDynamic>()->setKinematicTarget(poses[i]);
        }
        m_LastKinematicTargets.resize(m_Bodies.size());
        for (size_t i = 0; i < poses.size(); ++i)
        {
            m_LastKinematicTargets[i] = FromPx(poses[i]);
        }
        if (poseChanged)
        {
            // 일시정지 중 순간이동에도 몸통 캡슐과 디버그 윤곽이 즉시 따라간다.
            SyncCharacterCapsule();
        }
        error.clear();
        return true;
#else
        (void)boneWorld;
        (void)teleport;
        error = "Ragdoll requires an x64 PhysX build.";
        return false;
#endif
    }

    size_t Ragdoll::GetKinematicBodyCount() const
    {
        size_t count = 0;
#if defined(_M_X64)
        for (const physx::PxRigidBody* body : m_Bodies)
        {
            if (body->getRigidBodyFlags().isSet(PxRigidBodyFlag::eKINEMATIC))
            {
                ++count;
            }
        }
#endif
        return count;
    }

    Matrix4 Ragdoll::GetBoneWorld(size_t body) const
    {
#if defined(_M_X64)
        return FromPx(m_Bodies[body]->getGlobalPose()) * Invert(m_Asset.bodies[body].GetLocalTransform());
#else
        (void)body;
        return Matrix4(kIdentity);
#endif
    }
    bool Ragdoll::GetBodyPose(const std::string& bone, physx::PxTransform& pose) const
    {
#if defined(_M_X64)
        for (size_t body = 0; body < m_Bodies.size(); ++body)
        {
            if (m_Asset.bodies[body].bone == bone)
            {
                pose = m_Bodies[body]->getGlobalPose();
                return true;
            }
        }
#else
        (void)bone;
        (void)pose;
#endif
        return false;
    }

    bool Ragdoll::GetBodyCollisionShape(size_t body, physx::PxGeometryHolder& geometry,
        physx::PxTransform& inBone, physx::PxTransform& actualPose) const
    {
#if defined(_M_X64)
        if (!m_CollisionEnabled || body >= m_Bodies.size() || body >= m_Asset.bodies.size() ||
            m_Bodies[body]->getNbShapes() != 1)
        {
            return false;
        }
        PxShape* shape = nullptr;
        m_Bodies[body]->getShapes(&shape, 1);
        if (!shape || !shape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) ||
            shape->getFlags().isSet(PxShapeFlag::eTRIGGER_SHAPE))
        {
            return false;
        }
        // 실제 바디에 연결된 형상의 크기와 로컬 오프셋을 그대로 복사한다.
        geometry.storeAny(shape->getGeometry());
        inBone = ToPx(m_Asset.bodies[body].GetLocalTransform()) * shape->getLocalPose();
        actualPose = m_Bodies[body]->getGlobalPose() * shape->getLocalPose();
        return inBone.isSane() && actualPose.isSane();
#else
        (void)body;
        (void)geometry;
        (void)inBone;
        (void)actualPose;
        return false;
#endif
    }

    Vector3 Ragdoll::GetPosition() const
    {
        return IsActive() ? Vector3(GetBoneWorld(0).GetW()) : Vector3(kZero);
    }
    bool Ragdoll::GetCenterOfMass(Vector3& center, float& totalMass) const
    {
        center = Vector3(kZero);
        totalMass = 0;
#if defined(_M_X64)
        double massSum = 0, x = 0, y = 0, z = 0;
        for (const physx::PxRigidBody* body : m_Bodies)
        {
            const float mass = body->getMass();
            if (!std::isfinite(mass) || mass <= 0)
            {
                return false;
            }
            massSum += mass;
            if (!m_Articulation)
            {
                const PxVec3 position = (body->getGlobalPose() * body->getCMassLocalPose()).p;
                if (!position.isFinite())
                {
                    return false;
                }
                x += double(mass) * position.x;
                y += double(mass) * position.y;
                z += double(mass) * position.z;
            }
        }
        if (massSum <= 0)
        {
            return false;
        }
        if (m_Articulation)
        {
            if (!m_Articulation->getScene())
            {
                return false;
            }
            // false를 전달해 월드 공간의 전체 질량중심을 구한다.
            const PxVec3 position = m_Articulation->computeArticulationCOM(false);
            if (!position.isFinite())
            {
                return false;
            }
            center = Vector3(position.x, position.y, position.z);
        }
        else
        {
            center = Vector3(float(x / massSum), float(y / massSum), float(z / massSum));
        }
        totalMass = float(massSum);
        return true;
#else
        return false;
#endif
    }

    bool Ragdoll::GetCenterOfMassVelocity(Vector3& velocity) const
    {
        velocity = Vector3(kZero);
#if defined(_M_X64)
        double massSum = 0, x = 0, y = 0, z = 0;
        for (const physx::PxRigidBody* body : m_Bodies)
        {
            const float mass = body->getMass();
            const PxVec3 linear = body->getLinearVelocity();
            if (!body->getScene() || !std::isfinite(mass) || mass <= 0 || !linear.isFinite())
            {
                return false;
            }
            // PhysX의 선속도는 바디 원점이 아니라 질량중심의 속도다.
            massSum += mass;
            x += double(mass) * linear.x;
            y += double(mass) * linear.y;
            z += double(mass) * linear.z;
        }
        if (massSum > 0 && std::isfinite(massSum))
        {
            velocity = Vector3(float(x / massSum), float(y / massSum), float(z / massSum));
            return true;
        }
#endif
        return false;
    }

    bool Ragdoll::GetBodyGroundContact(size_t body, PhysicsGroundContact& contact) const
    {
#if defined(_M_X64)
        contact = {};
        return m_World && m_CollisionEnabled && body < m_Bodies.size() &&
            m_World->GetGroundContact(*m_Bodies[body], contact, m_QueryOwner);
#else
        (void)body;
        (void)contact;
        return false;
#endif
    }

    bool Ragdoll::AreBodiesInContact(size_t first, size_t second) const
    {
#if defined(_M_X64)
        return m_World && m_CollisionEnabled && first < m_Bodies.size() && second < m_Bodies.size() &&
            m_World->HasContact(*m_Bodies[first], *m_Bodies[second]);
#else
        (void)first;
        (void)second;
        return false;
#endif
    }

    float Ragdoll::GetExternalImpactImpulse() const
    {
        float impulse = 0;
#if defined(_M_X64)
        if (m_World && m_CollisionEnabled)
        {
            for (const physx::PxRigidBody* body : m_Bodies)
            {
                impulse += m_World->GetExternalImpactImpulse(*body, m_QueryOwner);
            }
        }
#endif
        return impulse;
    }

    void Ragdoll::InvalidateContactState(bool resetReaction)
    {
        const bool restoreDrives = resetReaction && !m_Articulation && m_DrivesEnabled && m_ImpactReaction.IsYielding();
        ++m_ContactRevision;
        m_ImpactSampleStep = UINT64_MAX;
        m_ImpactSampleClock = UINT64_MAX;
        m_ExternalImpacts.clear();
        if (resetReaction)
        {
            m_ImpactReaction = {};
        }
        if (restoreDrives)
        {
            ConfigureD6JointDrives();
            ConfigureRootSupportDrives();
        }
        m_HorizontalSupportForce = physx::PxVec3(0);
        m_HorizontalSupportStep = UINT64_MAX;
#if defined(_M_X64)
        if (m_World)
        {
            if (m_CharacterCapsuleBody)
            {
                m_World->InvalidateContacts(*m_CharacterCapsuleBody);
            }
            for (const physx::PxRigidBody* body : m_Bodies)
            {
                m_World->InvalidateContacts(*body);
            }
        }
#endif
    }

    void Ragdoll::AddVelocity(Vector3 velocity)
    {
        if (!IsSimulating())
        {
            return;
        }
#if defined(_M_X64)
        const PxVec3 delta(float(velocity.GetX()), float(velocity.GetY()), float(velocity.GetZ()));
        if (delta.isFinite())
        {
            if (m_Articulation)
            {
                m_Articulation->setRootLinearVelocity(m_Articulation->getRootLinearVelocity() + delta);
                m_Articulation->updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
                return;
            }
            for (physx::PxRigidBody* body : m_Bodies)
            {
                if (!(body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
                {
                    body->addForce(delta, PxForceMode::eVELOCITY_CHANGE);
                }
            }
        }
#else
        (void)velocity;
#endif
    }
    void Ragdoll::SetQueryOwner(void* owner, bool isCharacter)
    {
        if (m_QueryOwner != owner)
        {
            m_ImpactSampleStep = UINT64_MAX;
        }
        m_QueryOwner = owner;
        m_QueryOwnerIsCharacter = isCharacter;
#if defined(_M_X64)
        if (m_CharacterCapsuleBody)
        {
            m_CharacterCapsuleBody->userData = owner;
        }
        const uint32_t characterFlag = isCharacter ? PhysicsWorld::CharacterQueryFlag : 0u;
        for (physx::PxRigidBody* body : m_Bodies)
        {
            body->userData = owner;
            const physx::PxU32 count = body->getNbShapes();
            for (physx::PxU32 index = 0; index < count; ++index)
            {
                physx::PxShape* shape = nullptr;
                body->getShapes(&shape, 1, index);
                physx::PxFilterData data = shape->getQueryFilterData();
                if ((data.word0 & PhysicsWorld::CharacterQueryFlag) != characterFlag)
                {
                    data.word0 = (data.word0 & ~PhysicsWorld::CharacterQueryFlag) | characterFlag;
                    shape->setQueryFilterData(data);
                }
            }
        }
#else
        (void)owner;
#endif
    }

    float Ragdoll::GetMaxAnchorError() const
    {
        float result = 0;
#if defined(_M_X64)
        for (physx::PxD6Joint* joint : m_Joints)
        {
            PxRigidActor* a;
            PxRigidActor* b;
            joint->getActors(a, b);
            result = PxMax(result, ((a->getGlobalPose() * joint->getLocalPose(PxJointActorIndex::eACTOR0)).p - (b->getGlobalPose() * joint->getLocalPose(PxJointActorIndex::eACTOR1)).p).magnitude());
        }
#endif
        return result;
    }
    float Ragdoll::GetMaxAngularError(size_t* worstJoint) const
    {
        float result = 0;
        if (worstJoint)
        {
            *worstJoint = 0;
        }
#if defined(_M_X64)
        for (size_t i = 0; i < m_Joints.size(); ++i)
        {
            const float previous = result;
            const PARS::PhysicsConstraint& data = m_Asset.constraints[i];
            if (m_Articulation)
            {
                const PhysicsJointMotion motions[] = {data.twist, data.swingY, data.swingZ};
                const float lower[] = {data.twistMin, -data.swingYLimit, data.swingZMin};
                const float upper[] = {data.twistMax, data.swingYLimit, data.swingZMax};
                for (int axis = 0; axis < 3; ++axis)
                {
                    const float position = m_ArticulationJoints[i]->getJointPosition(PxArticulationAxis::Enum(axis));
                    if (motions[axis] == PhysicsJointMotion::Locked)
                    {
                        result = PxMax(result, PxAbs(position));
                    }
                    else if (motions[axis] == PhysicsJointMotion::Limited)
                    {
                        result = PxMax(result, PxMax(lower[axis] - position, position - upper[axis]));
                    }
                }
                if (worstJoint && result > previous)
                {
                    *worstJoint = i;
                }
                continue;
            }
            const physx::PxD6Joint* joint = m_Joints[i];
            // 상대 쿼터니언의 부호가 바뀌면 PhysX가 +/-2pi 부근의 동등한 각도를 반환할 수 있다.
            // 제한을 검사할 때는 최단 트위스트 각도를 사용한다.
            const float twist = std::remainder(joint->getTwistAngle(), PxTwoPi);
            if (data.twist == PhysicsJointMotion::Locked)
            {
                result = PxMax(result, PxAbs(twist));
            }
            else if (data.twist == PhysicsJointMotion::Limited)
            {
                result = PxMax(result, PxMax(data.twistMin - twist, twist - data.twistMax));
            }
            if (data.swingY == PhysicsJointMotion::Limited && data.swingZ == PhysicsJointMotion::Limited &&
                !data.HasAsymmetricSwingZLimit())
            {
                // 각 좌표가 개별 제한 이내여도 대각선 스윙은 실제 타원형 원뿔을 벗어날 수 있다.
                // 이 SDK의 ConeLimitHelperTanLess가 사용하는 각도 타원을 기준으로
                // 방사 방향의 각도 초과량을 측정한다.
                // 이는 오차 지표이며 솔버의 접촉 법선은 아니다.
                const float y = joint->getSwingYAngle(), z = joint->getSwingZAngle();
                const float ny = y / data.swingYLimit;
                const float nz = z / data.swingZMax;
                const float ellipseRadius = std::sqrt(ny * ny + nz * nz);
                if (ellipseRadius > 1)
                {
                    const float ty = std::tan(y * .25f), tz = std::tan(z * .25f);
                    const float py = std::tan(y / ellipseRadius * .25f), pz = std::tan(z / ellipseRadius * .25f);
                    const float r2 = ty * ty + tz * tz, p2 = py * py + pz * pz;
                    // 실제 순수 스윙 쿼터니언과 경계의 순수 스윙 쿼터니언을 내적한다.
                    const float dot = ((1 - r2) * (1 - p2) + 4 * (ty * py + tz * pz)) / ((1 + r2) * (1 + p2));
                    result = PxMax(result, 2 * std::acos(PxClamp(PxAbs(dot), 0.0f, 1.0f)));
                }
            }
            else
            {
                if (data.swingY != PhysicsJointMotion::Free)
                {
                    result = PxMax(result, PxAbs(joint->getSwingYAngle()) - (data.swingY == PhysicsJointMotion::Locked ? 0 : data.swingYLimit));
                }
                if (data.swingZ != PhysicsJointMotion::Free)
                {
                    const float angle = joint->getSwingZAngle();
                    const float lower = data.swingZ == PhysicsJointMotion::Locked ? 0 : data.swingZMin;
                    const float upper = data.swingZ == PhysicsJointMotion::Locked ? 0 : data.swingZMax;
                    result = PxMax(result, PxMax(lower - angle, angle - upper));
                }
            }
            if (worstJoint && result > previous)
            {
                *worstJoint = i;
            }
        }
#endif
        return result;
    }
    float Ragdoll::GetLowestPoint() const
    {
        float result = 1e30f;
#if defined(_M_X64)
        for (const physx::PxRigidBody* body : m_Bodies)
        {
            result = PxMin(result, body->getWorldBounds(1.0f).minimum.y);
        }
#endif
        return result;
    }
    bool Ragdoll::IsFinite() const
    {
#if defined(_M_X64)
        if (m_CharacterCapsuleBody && (!m_CharacterCapsuleBody->getGlobalPose().isValid() ||
            !m_CharacterCapsuleBody->getLinearVelocity().isFinite() || !m_CharacterCapsuleBody->getAngularVelocity().isFinite()))
        {
            return false;
        }
        for (physx::PxRigidBody* body : m_Bodies)
        {
            if (!body->getGlobalPose().isValid() || !body->getLinearVelocity().isFinite() || !body->getAngularVelocity().isFinite())
            {
                return false;
            }
        }
#endif
        return true;
    }
}
