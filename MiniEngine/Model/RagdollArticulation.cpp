#include "Ragdoll.h"
#include <algorithm>
#include "PhysicsPose.h"
#include <cmath>
#if defined(_M_X64)
#include "PhysicsWorld.h"
using namespace physx;
#endif
using namespace Math;

namespace PARS
{
#if defined(_M_X64)
    namespace
    {
        PxVec3 ToPx(Vector3 v)
        {
            return PxVec3(float(v.GetX()), float(v.GetY()), float(v.GetZ()));
        }

        PxTransform ToPx(const Matrix4& value)
        {
            const PARS::PhysicsJointFrame frame = PhysicsJointFrame::FromTransform(value);
            return PxTransform(PxVec3(frame.offset.x, frame.offset.y, frame.offset.z),
                PxQuat(frame.rotation.x, frame.rotation.y, frame.rotation.z, frame.rotation.w));
        }

        PxVec3 RotationVector(PxQuat rotation)
        {
            if (rotation.w < 0)
            {
                rotation = -rotation;
            }
            float angle;
            PxVec3 axis;
            rotation.toRadiansAndUnitAxis(angle, axis);
            return axis * angle;
        }

        constexpr PxArticulationAxis::Enum AngularAxes[] = {
            PxArticulationAxis::eTWIST, PxArticulationAxis::eSWING1, PxArticulationAxis::eSWING2};

        // 다른 구동 축은 자세를 유지한다고 근사하고, 자유로운 베이스/무구동 축은 제거한다.
        // I = Mii - MiF * inverse(MFF) * MFi. 질량 배율이 아니라 실제 관절 위치와 바디 관성에서 나온다.
        std::vector<double> FactorFreeMass(const float* massMatrix, unsigned count, const std::vector<unsigned>& freeAxes)
        {
            const size_t freeCount = freeAxes.size();
            std::vector<double> lower(freeCount * freeCount, 0);
            for (size_t row = 0; row < freeCount; ++row)
            {
                for (size_t col = 0; col <= row; ++col)
                {
                    double value = massMatrix[freeAxes[row] * count + freeAxes[col]];
                    for (size_t k = 0; k < col; ++k)
                    {
                        value -= lower[row * freeCount + k] * lower[col * freeCount + k];
                    }
                    lower[row * freeCount + col] = row == col ? std::sqrt((std::max)(value, 1e-12)) : value / lower[col * freeCount + col];
                }
            }
            return lower;
        }

        std::vector<float> ControlInertias(const float* massMatrix, unsigned count, const std::vector<unsigned>& freeAxes)
        {
            const size_t freeCount = freeAxes.size();
            const std::vector<double> lower = FactorFreeMass(massMatrix, count, freeAxes);
            std::vector<float> result(count);
            std::vector<double> projected(freeCount);
            for (unsigned axis = 0; axis < count; ++axis)
            {
                double inertia = massMatrix[axis * count + axis];
                for (size_t row = 0; row < freeCount; ++row)
                {
                    double value = massMatrix[freeAxes[row] * count + axis];
                    for (size_t col = 0; col < row; ++col)
                    {
                        value -= lower[row * freeCount + col] * projected[col];
                    }
                    projected[row] = value / lower[row * freeCount + row];
                    inertia -= projected[row] * projected[row];
                }
                result[axis] = static_cast<float>((std::max)(inertia, 0.0));
            }
            return result;
        }

        void BlendControlInertias(const PxArticulationCache& cache, unsigned count, const std::vector<unsigned>& releasedAxes,
            float supportScale, std::vector<float>& inertias)
        {
            const std::vector<float> released = ControlInertias(cache.massMatrix, count, releasedAxes);
            for (unsigned axis = 6; axis < count; ++axis)
            {
                inertias[axis] = released[axis] + supportScale * (inertias[axis] - released[axis]);
            }
        }

        // M_FF*a_F = (J^T F)_F - w*(G+C)_F - M_FD*a_D를 풀어 자유축의 구동력을 0으로 둔다.
        // 지면 하중은 예상 외력이며 실제 접촉과 관절 PD는 PhysX 솔버가 별도로 처리한다.
        void ResolveFreeAcceleration(const PxArticulationCache& cache, unsigned count,
            const std::vector<unsigned>& freeAxes, float weight, const std::vector<float>& contactForce,
            std::vector<float>& acceleration)
        {
            const size_t n = freeAxes.size();
            const std::vector<double> lower = FactorFreeMass(cache.massMatrix, count, freeAxes);
            for (unsigned axis : freeAxes)
            {
                acceleration[axis] = 0;
            }
            std::vector<double> solution(n);
            for (size_t i = 0; i < n; ++i)
            {
                const unsigned row = freeAxes[i];
                double value = contactForce[row] - weight * (cache.gravityCompensationForce[row] + cache.coriolisForce[row]);
                for (unsigned j = 0; j < count; ++j)
                {
                    value -= cache.massMatrix[row * count + j] * double(acceleration[j]);
                }
                for (size_t j = 0; j < i; ++j)
                {
                    value -= lower[i * n + j] * solution[j];
                }
                solution[i] = value / lower[i * n + i];
            }
            for (size_t i = n; i-- > 0;)
            {
                for (size_t j = i + 1; j < n; ++j)
                {
                    solution[i] -= lower[j * n + i] * solution[j];
                }
                solution[i] /= lower[i * n + i];
                acceleration[freeAxes[i]] = float(solution[i]);
            }
        }
    }
#endif

    bool Ragdoll::CreateArticulation(PhysicsWorld& world, const std::vector<Matrix4>& boneWorld, std::string& error)
    {
#if defined(_M_X64)
        const size_t count = m_Asset.bodies.size();
        std::vector<int> parent(count, -1), inbound(count, -1);
        for (size_t i = 0; i < m_Asset.constraints.size(); ++i)
        {
            const PARS::PhysicsConstraint& joint = m_Asset.constraints[i];
            const int child = m_Asset.FindBody(joint.childBone);
            if (parent[child] >= 0)
            {
                error = "Articulation requires exactly one parent per body.";
                return false;
            }
            parent[child] = m_Asset.FindBody(joint.parentBone);
            inbound[child] = static_cast<int>(i);
        }
        for (size_t i = 0; i < count; ++i)
        {
            if (parent[i] < 0)
            {
                if (m_ArticulationRoot >= 0)
                {
                    error = "Articulation requires a connected PA with one root.";
                    return false;
                }
                m_ArticulationRoot = static_cast<int>(i);
            }
        }
        if (m_ArticulationRoot < 0 || m_Asset.constraints.size() + 1 != count)
        {
            error = "Articulation requires an acyclic PA tree.";
            return false;
        }
        m_Articulation = world.CreateArticulation();
        if (!m_Articulation)
        {
            error = "Could not create articulated ragdoll.";
            return false;
        }
        m_Articulation->setName("RagdollArticulation");
        m_Articulation->setArticulationFlag(PxArticulationFlag::eDRIVE_LIMITS_ARE_FORCES, true);
        m_Articulation->setSolverIterationCounts(32, 8);
        m_Bodies.resize(count, nullptr);
        m_BoneNodes.resize(count);
        m_ArticulationJoints.resize(m_Asset.constraints.size(), nullptr);
        size_t created = 0;
        while (created < count)
        {
            const size_t previous = created;
            for (size_t i = 0; i < count; ++i)
            {
                if (m_Bodies[i] || (parent[i] >= 0 && !m_Bodies[parent[i]]))
                {
                    continue;
                }
                const PARS::PhysicsBody& body = m_Asset.bodies[i];
                const int node = static_cast<int>(std::find(m_BoneNames.begin(), m_BoneNames.end(), body.bone) - m_BoneNames.begin());
                const physx::PxTransform pose = ToPx(PhysicsBoneFrame(boneWorld[node]) * body.GetLocalTransform());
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
                physx::PxArticulationLink* parentLink = parent[i] < 0 ? nullptr : m_Bodies[parent[i]]->is<PxArticulationLink>();
                physx::PxArticulationLink* link = world.CreateArticulationLink(*m_Articulation, parentLink, pose, geometry.any(), body.mass, body.bone.c_str(), body.material);
                if (!link)
                {
                    error = "Could not create articulation link: " + body.bone;
                    return false;
                }
                m_Bodies[i] = link;
                m_BoneNodes[i] = node;
                ++created;
                if (!parentLink)
                {
                    continue;
                }
                physx::PxArticulationJointReducedCoordinate* joint = link->getInboundJoint();
                const PARS::PhysicsConstraint& data = m_Asset.constraints[inbound[i]];
                const physx::PxTransform parentFrame = ToPx(data.parentFrame.GetTransform());
                const physx::PxTransform childFrame = ToPx(data.childFrame.GetTransform());
                joint->setParentPose(parentFrame);
                joint->setChildPose(childFrame);
                joint->setJointType(PxArticulationJointType::eSPHERICAL);
                joint->setName(data.childBone.c_str());
                // 이 SDK는 새 마찰값을 0으로 설정해도 구형 기본 마찰(0.05)이 남는다.
                // 기본 상태는 PD로 제동하고, 사망 후 팔의 점성 마찰은 패시브 전환 시 설정한다.
#pragma warning(push)
#pragma warning(disable : 4996)
                joint->setFrictionCoefficient(0);
#pragma warning(pop)
                // 현재 PhysX의 구면 관절은 회전 벡터 좌표와 축별 제한을 쓴다.
                const PxVec3 position = RotationVector((parentLink->getGlobalPose() * parentFrame).q.getConjugate() * (pose * childFrame).q);
                const PhysicsJointMotion motions[] = {data.twist, data.swingY, data.swingZ};
                const float lower[] = {data.twistMin, -data.swingYLimit, data.swingZMin};
                const float upper[] = {data.twistMax, data.swingYLimit, data.swingZMax};
                for (int axis = 0; axis < 3; ++axis)
                {
                    // 잠긴 축도 3축 구면 관절의 내부 제한으로 처리해 회전 좌표의 순서를 유지한다.
                    const physx::PxArticulationMotion::Enum motion = motions[axis] == PhysicsJointMotion::Free ? PxArticulationMotion::eFREE : PxArticulationMotion::eLIMITED;
                    joint->setMotion(AngularAxes[axis], motion);
                    const bool locked = motions[axis] == PhysicsJointMotion::Locked;
                    joint->setLimitParams(AngularAxes[axis], PxArticulationLimit(locked ? -1e-6f : lower[axis], locked ? 1e-6f : upper[axis]));
                    joint->setMaxJointVelocity(AngularAxes[axis], DefaultJointSpeedLimit);
                    joint->setFrictionParams(AngularAxes[axis], PxJointFrictionParams(0, 0, 0));
                    joint->setJointPosition(AngularAxes[axis], position[axis]);
                    joint->setDriveTarget(AngularAxes[axis], position[axis]);
                }
                m_ArticulationJoints[inbound[i]] = joint;
            }
            if (created == previous)
            {
                error = "Articulation PA contains a cycle or disconnected bodies.";
                return false;
            }
        }
        if (!world.AddArticulation(*m_Articulation))
        {
            error = "Could not register articulation in the physics world.";
            return false;
        }
        m_Articulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
        m_ArticulationCache = m_Articulation->createCache();
        if (!m_ArticulationCache)
        {
            error = "Could not allocate articulation dynamics cache.";
            return false;
        }
        // PhysX의 내부 링크 순서는 PA의 배열 순서와 다를 수 있다.
        std::vector<unsigned> dofs(count), offsets(count);
        for (const physx::PxRigidBody* body : m_Bodies)
        {
            const physx::PxArticulationLink* link = body->is<PxArticulationLink>();
            dofs[link->getLinkIndex()] = link->getInboundJointDof();
        }
        for (size_t i = 1; i < count; ++i)
        {
            offsets[i] = offsets[i - 1] + dofs[i - 1];
        }
        for (const PARS::PhysicsConstraint& joint : m_Asset.constraints)
        {
            const physx::PxArticulationLink* link = m_Bodies[m_Asset.FindBody(joint.childBone)]->is<PxArticulationLink>();
            m_ArticulationDofOffsets.push_back(offsets[link->getLinkIndex()]);
        }
        return true;
#else
        (void)world;
        (void)boneWorld;
        error = "Articulation requires x64 PhysX.";
        return false;
#endif
    }

    bool Ragdoll::PrepareStandby(std::string& error)
    {
        if (!m_Asset.UsesArticulation())
        {
            m_Standby.reset();
            return true;
        }
        if (m_Standby)
        {
            // 이름 문자열과 PhysX 객체는 유지하고 드라이브 설정만 전달한다.
            for (size_t i = 0; i < m_Asset.constraints.size(); ++i)
            {
                m_Standby->m_Asset.constraints[i].useSlerpDrive = m_Asset.constraints[i].useSlerpDrive;
                for (int axis = 0; axis < 3; ++axis)
                {
                    m_Standby->m_Asset.constraints[i].drives[axis] = m_Asset.constraints[i].drives[axis];
                }
            }
            return true;
        }
        std::vector<Matrix4> pose(m_BoneNames.size(), Matrix4(kIdentity));
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            pose[m_BoneNodes[i]] = GetBoneWorld(i);
        }
        std::unique_ptr<PARS::Ragdoll> prepared = std::make_unique<Ragdoll>();
        if (!prepared->CreateConfiguration(*m_World, m_Asset, m_BoneNames, pose, Vector3(kZero), error, !IsSimulating()))
        {
            return false;
        }
        // 캐시는 씬에 등록한 뒤 생성해야 한다. 준비가 끝나면 simulate 전에 즉시 분리한다.
        if (!prepared->SetSceneActive(false, error))
        {
            return false;
        }
        m_Standby = std::move(prepared);
        return true;
    }

    bool Ragdoll::SetSceneActive(bool active, std::string& error)
    {
#if defined(_M_X64)
        if (!active)
        {
            ReleaseWoundGrip();
            RemoveCharacterCapsule();
            InvalidateContactState();
        }
        if (m_Articulation)
        {
            if (active && !m_Articulation->getScene() && !m_World->AddArticulation(*m_Articulation))
            {
                error = "Could not reactivate the prepared articulation.";
                return false;
            }
            if (!active && m_Articulation->getScene())
            {
                m_Articulation->getScene()->removeArticulation(*m_Articulation, false);
            }
        }
        else
        {
            for (physx::PxRigidBody* body : m_Bodies)
            {
                if (active && !body->getScene() && !m_World->AddRigidBody(*body->is<PxRigidDynamic>()))
                {
                    std::string ignored;
                    SetSceneActive(false, ignored);
                    error = "Could not reactivate the prepared kinematic bodies.";
                    return false;
                }
                if (!active && body->getScene())
                {
                    body->getScene()->removeActor(*body, false);
                }
            }
        }
        error.clear();
        return true;
#else
        (void)active;
        error = "Ragdoll requires an x64 PhysX build.";
        return false;
#endif
    }

    bool Ragdoll::ResetSimulationPose(const std::vector<Matrix4>& boneWorld,
        const std::vector<Vector3>& linear, const std::vector<Vector3>& angular, std::string& error)
    {
#if defined(_M_X64)
        std::vector<PxTransform> poses;
        poses.reserve(m_Bodies.size());
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            const physx::PxTransform pose = ToPx(PhysicsBoneFrame(boneWorld[m_BoneNodes[i]]) * m_Asset.bodies[i].GetLocalTransform());
            if (!pose.isValid() || !ToPx(linear[i]).isFinite() || !ToPx(angular[i]).isFinite())
            {
                error = "Prepared ragdoll received an invalid pose or velocity.";
                return false;
            }
            poses.push_back(pose);
        }
        InvalidateContactState();
        m_HasDriveTargets = m_HasSupportTarget = false;
        m_DriveTargets.clear();
        m_PreviousArticulationTargetVelocity.clear();
        m_LastKinematicTargets.clear();
        m_AnimatedLinearVelocity.clear();
        m_AnimatedAngularVelocity.clear();
        m_MaxTargetClampAngle = 0;
        if (m_Articulation)
        {
            // 트리가 바뀌지 않은 재등록에서는 캐시를 재사용하고 이전 힘만 지운다.
            m_Articulation->zeroCache(*m_ArticulationCache);
            m_Articulation->applyCache(*m_ArticulationCache, PxArticulationCacheFlag::eFORCE, false);
            m_Articulation->setRootGlobalPose(poses[m_ArticulationRoot], false);
            for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
            {
                const PARS::PhysicsConstraint& data = m_Asset.constraints[i];
                const physx::PxTransform parent = poses[m_Asset.FindBody(data.parentBone)] * ToPx(data.parentFrame.GetTransform());
                const physx::PxTransform child = poses[m_Asset.FindBody(data.childBone)] * ToPx(data.childFrame.GetTransform());
                const physx::PxVec3 position = RotationVector(parent.q.getConjugate() * child.q);
                for (int axis = 0; axis < 3; ++axis)
                {
                    m_ArticulationJoints[i]->setJointPosition(AngularAxes[axis], position[axis]);
                    m_ArticulationJoints[i]->setDriveTarget(AngularAxes[axis], position[axis], false);
                    m_ArticulationJoints[i]->setDriveVelocity(AngularAxes[axis], 0, false);
                }
            }
            m_Articulation->updateKinematic(PxArticulationKinematicFlag::ePOSITION);
            SetArticulationVelocities(linear, angular);
            for (physx::PxRigidBody* body : m_Bodies)
            {
                body->clearForce();
                body->clearTorque();
            }
        }
        else if (!UpdateKinematicPose(boneWorld, true, error))
        {
            return false;
        }
        error.clear();
        return true;
#else
        (void)boneWorld;
        (void)linear;
        (void)angular;
        error = "Ragdoll requires an x64 PhysX build.";
        return false;
#endif
    }

    bool Ragdoll::RebuildSimulation(bool simulate, Vector3 velocity, std::string& error, bool inheritAnimationVelocity)
    {
#if defined(_M_X64)
        if (!ToPx(velocity).isFinite())
        {
            error = "Invalid initial velocity.";
            return false;
        }
        std::vector<Matrix4> pose(m_BoneNames.size(), Matrix4(kIdentity));
        std::vector<Vector3> linear(m_Bodies.size(), velocity), angular(m_Bodies.size(), Vector3(kZero));
        for (size_t i = 0; i < m_Bodies.size(); ++i)
        {
            pose[m_BoneNodes[i]] = GetBoneWorld(i);
            if (IsSimulating())
            {
                const physx::PxVec3 v = m_Bodies[i]->getLinearVelocity();
                const physx::PxVec3 w = m_Bodies[i]->getAngularVelocity();
                linear[i] = Vector3(v.x, v.y, v.z);
                angular[i] = Vector3(w.x, w.y, w.z);
            }
            else if (inheritAnimationVelocity && m_AnimatedLinearVelocity.size() == m_Bodies.size())
            {
                linear[i] = m_AnimatedLinearVelocity[i];
                angular[i] = m_AnimatedAngularVelocity[i];
            }
        }
        if (m_Asset.UsesArticulation() && m_Standby && m_Standby->IsSimulating() == simulate &&
            m_Standby->UsesArticulation() == (simulate && m_Asset.UsesArticulation()))
        {
            if (!PrepareStandby(error) || !m_Standby->SetSceneActive(true, error))
            {
                return false;
            }
            if (!m_Standby->ResetSimulationPose(pose, linear, angular, error))
            {
                std::string ignored;
                m_Standby->SetSceneActive(false, ignored);
                return false;
            }
            m_Standby->SetQueryOwner(m_QueryOwner, m_QueryOwnerIsCharacter);
            m_Standby->SetCollisionEnabled(m_CollisionEnabled);
            m_Standby->SetKneeFlexionStiffnessEnabled(m_KneeFlexionStiffnessEnabled);
            m_Standby->SetJointPdScale(m_JointPdScale);
            m_Standby->SetPelvisHeightSupportScale(m_PelvisHeightSupportScale);
            m_Standby->SetPelvisRotationSupportScale(m_PelvisRotationSupportScale);
            m_Standby->SetArmDriveStrength(m_ArmDriveStrength);
            m_Standby->SetArmDriveScales(m_ArmDriveScales, m_ArmDriveOverride);
            m_Standby->SetDrivesEnabled(simulate && m_DrivesEnabled);
            m_Standby->SetFootDrivenSupport(simulate && m_FootDrivenSupport);
            if (simulate && IsRootSupported() &&
                !m_Standby->SetRootSupport(m_RootSupportWeight, m_SupportHorizontal, error))
            {
                std::string ignored;
                m_Standby->SetSceneActive(false, ignored);
                return false;
            }
            // 대기 구성은 골반 지지와 모터 이력을 남기지 않고 씬 밖에 보관한다.
            SetRootSupported(false, error);
            SetDrivesEnabled(false);
            SetSceneActive(false, error);
            SwapConfiguration(*m_Standby);
            error.clear();
            return true;
        }
        // PA의 드라이브 백엔드가 바뀐 경우에만 새 구성을 만든다.
        Ragdoll candidate;
        if (!candidate.Create(*m_World, m_Asset, m_BoneNames, pose, velocity, error, simulate))
        {
            return false;
        }
        candidate.SetQueryOwner(m_QueryOwner, m_QueryOwnerIsCharacter);
        candidate.SetCollisionEnabled(m_CollisionEnabled);
        candidate.SetKneeFlexionStiffnessEnabled(m_KneeFlexionStiffnessEnabled);
        candidate.SetJointPdScale(m_JointPdScale);
        candidate.SetPelvisHeightSupportScale(m_PelvisHeightSupportScale);
        candidate.SetPelvisRotationSupportScale(m_PelvisRotationSupportScale);
        candidate.SetArmDriveStrength(m_ArmDriveStrength);
        candidate.SetArmDriveScales(m_ArmDriveScales, m_ArmDriveOverride);
        if (simulate)
        {
            candidate.SetArticulationVelocities(linear, angular);
            candidate.SetDrivesEnabled(m_DrivesEnabled);
            candidate.SetFootDrivenSupport(m_FootDrivenSupport);
            if (IsRootSupported() && !candidate.SetRootSupport(m_RootSupportWeight, m_SupportHorizontal, error))
            {
                return false;
            }
        }
        // 백엔드만 교체할 때 상처와 시작 스텝은 같은 캐릭터에 남긴다.
        SwapConfiguration(candidate);
        m_Standby.swap(candidate.m_Standby);
        error.clear();
        return true;
#else
        (void)simulate;
        (void)velocity;
        (void)inheritAnimationVelocity;
        error = "Articulation requires x64 PhysX.";
        return false;
#endif
    }

    void Ragdoll::SetArticulationVelocities(const std::vector<Vector3>& linear, const std::vector<Vector3>& angular)
    {
#if defined(_M_X64)
        if (!m_Articulation)
        {
            for (size_t i = 0; i < m_Bodies.size(); ++i)
            {
                physx::PxRigidDynamic* body = m_Bodies[i]->is<PxRigidDynamic>();
                body->setLinearVelocity(ToPx(linear[i]));
                body->setAngularVelocity(ToPx(angular[i]));
            }
            return;
        }
        m_Articulation->setRootLinearVelocity(ToPx(linear[m_ArticulationRoot]));
        m_Articulation->setRootAngularVelocity(ToPx(angular[m_ArticulationRoot]));
        for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
        {
            const PARS::PhysicsConstraint& data = m_Asset.constraints[i];
            const int parent = m_Asset.FindBody(data.parentBone), child = m_Asset.FindBody(data.childBone);
            physx::PxArticulationJointReducedCoordinate* joint = m_ArticulationJoints[i];
            const physx::PxTransform frame = m_Bodies[child]->getGlobalPose() * joint->getChildPose();
            const physx::PxVec3 relative = frame.q.rotateInv(ToPx(angular[child] - angular[parent]));
            for (int axis = 0; axis < 3; ++axis)
            {
                joint->setJointVelocity(AngularAxes[axis], relative[axis]);
            }
        }
        m_Articulation->updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
#else
        (void)linear;
        (void)angular;
#endif
    }

    void Ragdoll::WakeBodies()
    {
#if defined(_M_X64)
        if (m_Articulation)
        {
            m_Articulation->wakeUp();
            return;
        }
        for (physx::PxRigidBody* body : m_Bodies)
        {
            if (!(body->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC))
            {
                body->is<PxRigidDynamic>()->wakeUp();
            }
        }
#endif
    }

    void Ragdoll::SetArticulationTarget(size_t index, Quaternion rotation, Vector3 angularVelocity)
    {
#if defined(_M_X64)
        DirectX::XMFLOAT4 q;
        DirectX::XMStoreFloat4(&q, rotation);
        const PARS::PhysicsConstraint& data = m_Asset.constraints[index];
        const physx::PxArticulationJointReducedCoordinate* joint = m_ArticulationJoints[index];
        const physx::PxRigidBody* childBody = m_Bodies[m_Asset.FindBody(data.childBone)];
        // 이 SDK의 spherical drive는 목표 벡터를 내부 motion matrix로 한 번 더 회전한다.
        // DyFeatherstoneArticulation::setupInternalConstraintsRecursive의 driveAxis 계산을 보정한다.
        // 관절 위치/제한 좌표는 그대로 두고, 드라이브에 전달하는 벡터만 역변환한다.
        const physx::PxTransform childJointInMass = childBody->getCMassLocalPose().getInverse() * joint->getChildPose();
        const physx::PxVec3 position = childJointInMass.q.rotateInv(RotationVector(PxQuat(q.x, q.y, q.z, q.w)));
        const physx::PxTransform parent = m_Bodies[m_Asset.FindBody(data.parentBone)]->getGlobalPose() * joint->getParentPose();
        const physx::PxTransform child = m_Bodies[m_Asset.FindBody(data.childBone)]->getGlobalPose() * joint->getChildPose();
        // 목표 차분은 부모 관절 좌표다. Articulation의 속도/토크 축은 현재 자식 관절 좌표다.
        const physx::PxVec3 velocity = child.q.rotateInv(parent.q.rotate(ToPx(angularVelocity)));
        for (int axis = 0; axis < 3; ++axis)
        {
            m_ArticulationJoints[index]->setDriveTarget(AngularAxes[axis], position[axis], false);
            m_ArticulationJoints[index]->setDriveVelocity(AngularAxes[axis], velocity[axis], false);
        }
#else
        (void)index;
        (void)rotation;
        (void)angularVelocity;
#endif
    }

    // 추가 보상 토크(중력 + 코리올리/원심력 + 목표 가속도에 필요한 관성 토크)는 우리 코드에서 계산해 PhysX에 전달한다.
    // 일반 관절 PD는 목표 회전/각속도와 강성/감쇠 계수를 전달하고, PD 토크 자체는 PhysX가 simulate()에서 계산한다.
    // 따라서 cache.jointForce에는 관절의 추가 보상 토크만 넣는다. 일반 관절 PD 토크를 여기서 직접 더하지 않는다.
    // 골반 회전 PD는 예외로, 이 함수 안에서 보정을 계산해 목표 가속도와 골반 토크에 반영한다.
    void Ragdoll::UpdateArticulationDrives(float deltaTime)
    {
#if defined(_M_X64)
        if (!m_Articulation || !m_ArticulationCache)
        {
            return;
        }
        PxArticulationCache& cache = *m_ArticulationCache;
        const bool compensate = m_DrivesEnabled && (IsRootSupported() || m_FootDrivenSupport);
        const bool drivePelvisRotation = compensate && deltaTime > 0 && m_HasSupportTarget && m_PelvisRotationSupportScale > 0.0f;
        const float supportWeight = m_RootSupportWeight;
        const float gravityWeight = m_FootDrivenSupport ? 1.0f : supportWeight;
        const unsigned count = 6 + m_Articulation->getDofs();
        const bool horizontalSupport = m_FootDrivenSupport && m_Simulating && m_DrivesEnabled &&
            m_CollisionEnabled && !IsRootAxisSupported(0) && !IsRootAxisSupported(2);
        const PxVec3 horizontalForce = horizontalSupport ? m_HorizontalSupportForce : PxVec3(0);
        std::vector<float> targetVelocity(count, 0), targetAcceleration(count, 0);
        std::vector<float> contactForce(count, 0);
        const std::array<float, 2> previousAnkleScales = m_SupportLoads.ankleDriveScales;
        m_SupportLoads = {};

        // 관절 드라이브와 골반 보조 또는 발 지지 제어가 켜져 있을 때 보상을 계산한다.
        if (compensate)
        {
            // 골반 지지 드라이브에 등록된 목표 선속도, 각속도를 읽는다
            PxVec3 linear, angular;
            linear = angular = PxVec3(0);
            if (m_SupportJoint)
            {
                m_SupportJoint->getDriveVelocity(linear, angular);
            }

            // 이 부분에서 6개의 항목에 관해서 값을 채운다. 3개의 목표 선속도 값, 3개의 각속도 보정 값
            for (int axis = 0; axis < 3; ++axis)
            {
                targetVelocity[axis] = IsRootAxisSupported(axis) ? linear[axis] : 0;
                targetVelocity[3 + axis] = angular[axis];
            }

            // 골반 6개를 제외하고 관절 수 * 3개의 목표 각속도
            for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
            {
                const float strength = GetJointDriveStrength(i);
                for (int axis = 0; axis < 3; ++axis)
                {
                    targetVelocity[6 + m_ArticulationDofOffsets[i] + axis] = strength > 0 ?
                        m_ArticulationJoints[i]->getDriveVelocity(AngularAxes[axis]) : 0;
                }
            }
            
            // 이전 각속도와 이번 각속도의 차이를 경과시간 만큼 나누어서 목표 각가속도를 채운다
            if (deltaTime > 0 && m_PreviousArticulationTargetVelocity.size() == count)
            {
                // 발 기반 지지 중에는 목표 가속도 보상을 지지 계수로 줄이지 않는다.
                const float accelerationWeight = m_FootDrivenSupport ? 1.0f : supportWeight;
                for (unsigned axis = 0; axis < count; ++axis)
                {
                    targetAcceleration[axis] = accelerationWeight *
                        (targetVelocity[axis] - m_PreviousArticulationTargetVelocity[axis]) / deltaTime;
                }
            }
        }

        // 팔의 애니메이션 가속도 선행 보상도 같은 강도로 줄여 약한 PD를 우회하지 않게 한다.
        for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
        {
            const float strength = GetJointDriveStrength(i);
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                targetAcceleration[6 + m_ArticulationDofOffsets[i] + axis] *= strength;
            }
        }

        // Weight edits at dt=0 must not erase the history needed by the next real step.
        if (!compensate)
        {
            m_PreviousArticulationTargetVelocity.clear();
        }
        else if (deltaTime > 0)
        {
            m_PreviousArticulationTargetVelocity = targetVelocity;
        }
        if (m_SupportJoint)
        {
            // 활성 제어 중에는 아래 질량행렬 PD가 골반 회전을 담당한다. 두 PD를 중복 적용하지 않는다.
            const float rotationWeight = supportWeight * GetProjectilePelvisDriveScale() * m_PelvisRotationSupportScale;
            const PxD6JointDrive rotation = compensate ? PxD6JointDrive() :
                PxD6JointDrive(PelvisAngularFrequency * PelvisAngularFrequency * rotationWeight,
                    2.0f * PelvisAngularDampingRatio * PelvisAngularFrequency * rotationWeight, PX_MAX_F32 * rotationWeight, true);
            m_SupportJoint->setDrive(PxD6Drive::eSLERP, rotation);
        }

        // 여기서는 골반의 pd보정으로 골반의 회전만 처리한다
        if (drivePelvisRotation)
        {
            const PxRigidBody* root = m_Bodies[m_ArticulationRoot];
            const PxVec3 error = RotationVector(m_SupportJoint->getDrivePosition().q * root->getGlobalPose().q.getConjugate());
            const PxVec3 velocity = root->getAngularVelocity();
            // 발 기반 지지는 A~B에서도 골반 회전의 복원과 제동을 유지한다. 지지 해제 조건은 기존 경로에서 처리한다.
            const float rotationWeight = (m_FootDrivenSupport ? 1.0f : supportWeight) * GetProjectilePelvisDriveScale();
            const float stiffness = PelvisAngularFrequency * PelvisAngularFrequency * rotationWeight;
            const float damping = 2.0f * PelvisAngularDampingRatio * PelvisAngularFrequency * rotationWeight;
            const float denominator = 1.0f + damping * deltaTime + stiffness * deltaTime * deltaTime; // pd식 분모
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                // 다음 스텝의 각도/속도로 PD를 평가하는 후진 오일러 근사다.
                // 회전 가속도를 먼저 정하고, M 전체에 곱해 축별 관성과 관절 반작용을 함께 반영한다.
                targetAcceleration[3 + axis] = (targetAcceleration[3 + axis] +
                    stiffness * (error[axis] - deltaTime * velocity[axis]) +
                    damping * (targetVelocity[3 + axis] - velocity[axis])) / denominator;
            }
        }

        // 각 관절 축을 돌리는데 필요한 "유효 관성"을 계산하는 부분. 이후 관절 PD의 강성,감쇠를 관성에 맞춰 정할 때 사용
        std::vector<float> inertias;
        std::vector<unsigned> freeAxes;
        std::vector<unsigned> freePelvisRotationAxes;
        if (m_DrivesEnabled)
        {
            // 각 관절에 필요한 토크가 함께 계산됨 이게 바로 관성행렬(질량 행렬 M). 현재 물리자세, 질량, 관성,연결 구조로 행렬을 계산
            // 질량 행렬은 골반과 관절의 가속도를 만들기 위해 필요한 힘, 토크의 관계를 나타냄. 연결된 바디들 사이의 영향도 포함
            m_Articulation->copyInternalStateToCache(cache, PxArticulationCacheFlag::eALL); // 현재 물리 상태 복사
            m_Articulation->commonInit();                                                   // 계산 준비
            m_Articulation->computeMassMatrix(cache);                                       // 몸 전체의 질량행렬 계산

            for (unsigned axis = 0; axis < 6; ++axis)
            {
                if (!IsRootAxisSupported(axis))
                {
                    freeAxes.push_back(axis);
                }
            }

            /*
                일종의 방어코드 
                예시) 팔꿈치 코터를 돌리는 상황
                몸통 - [어깨 관절] - 상완 - [팔꿈치 모터] - 하완
                이 상황에서 팔꿈치 모터가 하완을 돌리면, 상완에도 반대 토크가 들어간다(하완이 시계방향으로 돌때, 상완은 반시계)
                여기서 두갈래로 나뉜다. 
                1. 어깨가 잠겼거나 모터로 잡아주면 -> 상완이 버티는것으로보고 계산
                2. 어깨가 움직일 수 있고 모터가 없으면 -> 상완도 반작용으로 돌아갈 수 있다고 보고 계산함
                중요한건 "상완이 버티는 경우와 같이 돌아가는 경우에는, 팔꿈치 모터가 느끼는 관성이 달리진다" 따라서 팔꿈치 모터의 강성, 감쇠를 정할 때 이 차이를 알아야한다.
                이걸 freeAxes에 넣어서 controlInertias()에 팔꿈치 관성 계산할때, 이 어깨 축도 같이 움직일 수 있다고 고려해 라는 명령

                대부분의 관절에는 PD가 켜져 있어 관절 자유축은 적다. 자동 골반 지지에서는 X/Z를 항상 자유축에 넣는다.
            */   
            for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
            {
                const PhysicsConstraint& data = m_Asset.constraints[i];
                const PhysicsJointMotion motions[] = {data.twist, data.swingY, data.swingZ};
                for (int axis = 0; axis < 3; ++axis)
                {
                    const PhysicsAngularDrive& drive = data.drives[data.useSlerpDrive ? 0 : axis];
                    const bool driven = GetJointDriveStrength(i) > 0 && drive.enabled && drive.maxTorque > 0 &&
                        (drive.GetStiffness() > 0 || drive.GetDamping() > 0);
                    if (motions[axis] != PhysicsJointMotion::Locked && !driven)
                    {
                        freeAxes.push_back(6 + m_ArticulationDofOffsets[i] + axis);
                    }
                }
            }
            inertias = ControlInertias(cache.massMatrix, count, freeAxes);
            if (IsRootSupported() && m_PelvisRotationSupportScale > 0.0f && m_PelvisRotationSupportScale < 1.0f)
            {
                freePelvisRotationAxes = freeAxes;
                freePelvisRotationAxes.insert(freePelvisRotationAxes.end(), {3u, 4u, 5u});
                // 골반이 자유롭게 회전할 때 팔다리가 느끼는 관성까지 연속적으로 이어 준다.
                BlendControlInertias(cache, count, freePelvisRotationAxes, m_PelvisRotationSupportScale, inertias);
            }
            if (IsRootSupported() && supportWeight < 1)
            {
                std::vector<unsigned> releasedAxes = freeAxes;
                for (unsigned axis = 0; axis < 6; ++axis)
                {
                    if (IsRootAxisSupported(axis))
                    {
                        releasedAxes.push_back(axis);
                    }
                }
                BlendControlInertias(cache, count, releasedAxes, supportWeight, inertias);
            }
        }
        if (compensate)
        {
            // 중력보상과 코리올리 관성보상을 PxArticulationCache객체 cache에 멤버 포인터들이 가리키는 배열에 값을 저장한다.
            // 계산은 physX가 해줌. 그리고 아직 값을 적용시키는건아니고 cache에 저장만함
            m_Articulation->computeGravityCompensation(cache);
            m_Articulation->computeCoriolisCompensation(cache);
            contactForce = ComputeSupportGeneralizedForce();
            // 골반 질량중심에 가하는 외력은 자유 루트의 선형 행에만 직접 기여한다.
            // 같은 외력을 자유 가속도 계산에 포함해 관절 보상이 골반의 가속을 방해하지 않게 한다.
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                contactForce[axis] += horizontalForce[axis];
            }
            if (!freePelvisRotationAxes.empty())
            {
                // 외부 토크가 없는 골반의 각가속도에서 목표 각가속도까지 보간한다.
                // 같은 가속도로 다리 보상을 계산해야 골반을 고정한 것으로 가정한 토크가 남지 않는다.
                std::vector<float> freeAcceleration = targetAcceleration;
                ResolveFreeAcceleration(cache, count, freePelvisRotationAxes, gravityWeight, contactForce, freeAcceleration);
                for (unsigned axis = 3; axis < 6; ++axis)
                {
                    targetAcceleration[axis] = freeAcceleration[axis] +
                        m_PelvisRotationSupportScale * (targetAcceleration[axis] - freeAcceleration[axis]);
                }
            }
            ResolveFreeAcceleration(cache, count, freeAxes, gravityWeight, contactForce, targetAcceleration);

            // 이 부분에서 아티큘레이션의 루트 즉, 골반만 먼저 중력보상, 코리올리 원심력보상을 addTorque()로 적용한다.
            // 골반만 따로하는 이유는 골반은 부모 관절이 없으므로, 골반 자체의 월드 회전을 제어하려면 외부 토크를 가해야하기 때문이다.
            // 따라서 골반 토크를 별도로 적용하고, 뒤에서 관절 토크들을 적용하는 구조다.
            if (drivePelvisRotation)
            {
                // w*(G+C) + M*a - J^T F의 골반 회전 행(3~5)을 월드 공간 토크로 적용한다.
                // a에는 위에서 구한 골반 PD 보정이 포함된다. 같은 a를 아래 관절 행에도 사용하므로
                // 골반 보정에 필요한 팔다리의 반작용까지 계산된다. 발 지지 모드에서는 위치 D6를 쓰지 않는다.
                PxVec3 rootTorque(0);
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    const unsigned row = 3 + axis;
                    // a already contains weighted feed-forward and weighted pelvis PD.
                    // Scale only the bias here; multiplying the final torque again would give w^2.
                    rootTorque[axis] = gravityWeight * (cache.gravityCompensationForce[row] + cache.coriolisForce[row]) -
                        contactForce[row];
                    for (unsigned column = 0; column < count; ++column)
                    {
                        rootTorque[axis] += cache.massMatrix[row * count + column] * targetAcceleration[column];
                    }
                }
                // addTorque는 누적되므로 설정 변경(deltaTime=0)에서는 적용하지 않는다.
                m_Bodies[m_ArticulationRoot]->addTorque(rootTorque, PxForceMode::eFORCE, false);
            }
        }

        if (deltaTime > 0 && m_World && !horizontalForce.isZero() &&
            m_HorizontalSupportStep != m_World->GetStepCount())
        {
            m_Bodies[m_ArticulationRoot]->addForce(horizontalForce, PxForceMode::eFORCE, true);
            m_HorizontalSupportStep = m_World->GetStepCount();
        }

        // 하중이 바뀔 때 지지발의 강성과 감쇠를 서서히 바꾼다. 지지를 잃으면 기본값으로 돌아간다.
        for (size_t side = 0; side < m_SupportContacts.size(); ++side)
        {
            const RagdollSupportContact& contact = m_SupportContacts[side];
            if (m_FootDrivenSupport && contact.grounded && m_SupportLoads.ankleDriveScales[side] > 1.0f &&
                std::isfinite(contact.ankleDriveBlendTime) && contact.ankleDriveBlendTime > 0)
            {
                const float blend = deltaTime > 0 ? deltaTime / (contact.ankleDriveBlendTime + deltaTime) : 0;
                m_SupportLoads.ankleDriveScales[side] = previousAnkleScales[side] + blend *
                    (m_SupportLoads.ankleDriveScales[side] - previousAnkleScales[side]);
            }
        }

        // 각 관절 축에 필요한 보상 토크를 계산해 적용한다.
        for (size_t i = 0; i < m_ArticulationJoints.size(); ++i)
        {
            const PhysicsConstraint& data = m_Asset.constraints[i];
            const PhysicsJointMotion motions[] = {data.twist, data.swingY, data.swingZ};
            const float strength = GetJointDriveStrength(i);
            const float woundStrength = GetWoundStrength(i);
            const bool releaseKneeFlexion = IsKneeFlexionReleased(data);
            const float legSupportScale = m_PelvisHeightSupportScale < 1.0f && compensate && IsLowerBodyBone(data.childBone) ?
                m_PelvisHeightSupportScale : 1.0f;
            float ankleDriveScale = 1.0f;
            float inverseLandingTime = 0.0f;
            if (m_FootDrivenSupport)
            {
                const int childBody = m_Asset.FindBody(data.childBone);
                for (size_t side = 0; side < m_SupportContacts.size(); ++side)
                {
                    const RagdollSupportContact& foot = m_SupportContacts[side];
                    if (foot.grounded && foot.body == childBody)
                    {
                        ankleDriveScale = m_SupportLoads.ankleDriveScales[side];
                    }
                    if (foot.inverseLandingTime > 0 && childBody >= 0 &&
                        std::find(foot.swingNodes.begin(), foot.swingNodes.end(), m_BoneNodes[childBody]) != foot.swingNodes.end())
                    {
                        inverseLandingTime = foot.inverseLandingTime;
                    }
                }
            }
            for (int axis = 0; axis < 3; ++axis)
            {
                const PhysicsAngularDrive& drive = data.drives[data.useSlerpDrive ? 0 : axis];
                const bool enabled = m_DrivesEnabled && strength > 0 && drive.enabled && drive.maxTorque > 0 &&
                    motions[axis] != PhysicsJointMotion::Locked;
                const unsigned dof = m_ArticulationDofOffsets[i] + axis;
                float feedForward = 0;
                if (enabled && compensate)
                {
                    // 중력과 코리올리 보상에서 예상 지면 하중의 관절 기여분을 뺀다.
                    feedForward = gravityWeight * (cache.gravityCompensationForce[6 + dof] + cache.coriolisForce[6 + dof]) -
                        contactForce[6 + dof];

                    // 부모와 이웃 관절의 목표 가속도까지 질량 행렬에 곱해 관성 하중을 미리 보상한다.
                    // 예: 무릎이 가속할 때 발목이 감당하는 토크를 발목 오차가 커지기 전에 제공한다.
                    for (unsigned column = 0; column < count; ++column)
                    {
                        feedForward += cache.massMatrix[(6 + dof) * count + column] * targetAcceleration[column];
                    }
                }

                float remainingTorque = enabled ? PX_MAX_F32 : 0;
                if (enabled && woundStrength < 1.0f)
                {
                    // 다친 관절은 중력 보상도 약해진다. 남은 토크만 자세 추종에 쓸 수 있다.
                    const float limit = drive.maxTorque * woundStrength;
                    feedForward = PxClamp(feedForward * woundStrength, -.5f * limit, .5f * limit);
                    remainingTorque = limit - PxAbs(feedForward);
                }
                // 지면 하중과 중력·관성 보상을 합친 뒤 다리가 실제로 내는 토크에만 지지 배율을 적용한다.
                cache.jointForce[dof] = feedForward * legSupportScale;

                // 최신 Articulation에는 구형 internalCompliance가 없다. 다른 모터의 지지 상태를 반영한
                // 관성으로 Kp=I*omegaN^2, Kd=2*zeta*I*omegaN을 만들고 암시적 토크 드라이브에 전달한다.
                const float inertia = enabled && drive.useAcceleration ? inertias[6 + dof] : 1.0f;
                // 발목은 지지 하중에 맞춰 강성과 감쇠에 같은 배율을 적용해 회전 추종과 제동을 함께 높인다.
                float stiffness = enabled ? inertia * drive.GetStiffness() * ankleDriveScale * strength : 0.0f;
                float damping = enabled ? inertia * drive.GetDamping() * ankleDriveScale * std::sqrt(strength) : 0.0f;
                if (inverseLandingTime > 0 && stiffness > 0)
                {
                    // 남은 시간에 위치·속도 오차를 함께 0으로 보내는 3차 궤적의 피드백 계수다.
                    const float inverseTime = inverseLandingTime * std::sqrt(strength);
                    const float effectiveInertia = inertias[6 + dof];
                    stiffness = PxMax(stiffness, 6.0f * effectiveInertia * inverseTime * inverseTime);
                    damping = PxMax(damping, 4.0f * effectiveInertia * inverseTime);
                }
                // 무릎 굽힘축은 착지 보정 뒤에 강성만 풀어 각속도 감쇠를 유지한다.
                if (releaseKneeFlexion && AngularAxes[axis] == PxArticulationAxis::eTWIST)
                {
                    stiffness = 0.0f;
                }
                // 자세 추종에는 착지 보정까지 반영한 뒤 별도의 관절 PD 배율을 적용한다.
                const PxArticulationDrive motor(stiffness * m_JointPdScale, damping * m_JointPdScale,
                    remainingTorque * m_JointPdScale, PxArticulationDriveType::eFORCE);

                // 앞서 계산한 관성과 각 축에 대한 pd 구동식으로 motor값에 저장하고 관절 PD모터가 목표(target)을 얼마나 강하게 따라갈지 설정하는 함수
                m_ArticulationJoints[i]->setDriveParams(AngularAxes[axis], motor);
            }
        }

        // cache.jointforce의 관절 보상 토크를 아티큘레이션에 적용
        m_Articulation->applyCache(cache, PxArticulationCacheFlag::eFORCE, false);
#else
        (void)deltaTime;
#endif
    }
}
