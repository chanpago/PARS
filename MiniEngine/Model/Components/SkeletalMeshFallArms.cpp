#include "SkeletalMeshComponent.h"
#include "GameFramework/Actor.h"
#include "GameFramework/World.h"
#include "PhysicsWorld.h"
#include "foundation/PxMat33.h"
#include <algorithm>
#include <cmath>

using namespace PARS;
using namespace Math;
using namespace physx;

namespace
{
    float ElapsedSeconds(uint64_t startStep, uint64_t endStep)
    {
        return static_cast<float>((endStep - startStep) * PhysicsWorld::FixedDeltaTime);
    }

    PxTransform ToFrame(const Matrix4& matrix)
    {
        const PhysicsJointFrame frame = PhysicsJointFrame::FromTransform(PhysicsBoneFrame(matrix));
        return PxTransform(PxVec3(frame.offset.x, frame.offset.y, frame.offset.z),
            PxQuat(frame.rotation.x, frame.rotation.y, frame.rotation.z, frame.rotation.w));
    }

    struct WoundTorsoPose
    {
    public:
        WoundTorsoPose(const Ragdoll& ragdoll, const std::array<int, 3>& bodies, const PxVec3& fallbackForward)
            : plane(PxVec3(0), fallbackForward)
        {
            const size_t count = ragdoll.GetBodyCount();
            if (static_cast<size_t>(bodies[0]) >= count || static_cast<size_t>(bodies[1]) >= count ||
                static_cast<size_t>(bodies[2]) >= count)
            {
                return;
            }
            leftShoulder = ToFrame(ragdoll.GetBoneWorld(bodies[0])).p;
            rightShoulder = ToFrame(ragdoll.GetBoneWorld(bodies[1])).p;
            pelvis = ToFrame(ragdoll.GetBoneWorld(bodies[2])).p;
            const PxVec3 center = (leftShoulder + rightShoulder) * .5f;
            const PxVec3 facing = (center - pelvis).cross(rightShoulder - leftShoulder);
            plane = PxPlane(center, facing.magnitudeSquared() > 1e-8f ? facing.getNormalized() : fallbackForward);
            available = true;
        }

    public:
        bool AllowsReach(const PxVec3& point, bool waitingForFront = false) const
        {
            // 경계에서 손을 반복해서 붙였다 떼지 않도록 재접근은 몸 앞으로 2cm 돌아온 뒤에 허용한다.
            constexpr float resumeDepth = .02f;
            return !available || plane.distance(point) >= (waitingForFront ? resumeDepth : 0.0f);
        }

    public:
        PxPlane plane;
        PxVec3 leftShoulder{0};
        PxVec3 rightShoulder{0};
        PxVec3 pelvis{0};
        bool available = false;
    };

    Matrix4 ToMatrix(const PxTransform& frame)
    {
        return Matrix4(OrthogonalTransform(Quaternion(DirectX::XMVectorSet(frame.q.x, frame.q.y, frame.q.z, frame.q.w)),
            Vector3(frame.p.x, frame.p.y, frame.p.z)));
    }

    int FindNode(const PhysicsSkeleton& skeleton, const std::string& name)
    {
        for (size_t node = 0; node < skeleton.names.size(); ++node)
        {
            const std::string& candidate = skeleton.names[node];
            const size_t separator = candidate.find_last_of(':');
            if (candidate.substr(separator == std::string::npos ? 0 : separator + 1) == name)
            {
                return static_cast<int>(node);
            }
        }
        return -1;
    }

    int FindBody(const PhysicsSkeleton& skeleton, const Ragdoll& ragdoll, const std::string& name)
    {
        const std::vector<int>& nodes = ragdoll.GetBoneNodes();
        const int node = FindNode(skeleton, name);
        const std::vector<int>::const_iterator body = std::find(nodes.begin(), nodes.end(), node);
        return body != nodes.end() ? static_cast<int>(body - nodes.begin()) : -1;
    }

    FallArmJoint MakeArmJoint(const PhysicsAsset& asset, int index)
    {
        const PhysicsConstraint& constraint = asset.constraints[index];
        FallArmJoint joint;
        joint.index = index;
        joint.inParentBone = ToFrame(asset.bodies[asset.FindBody(constraint.parentBone)].GetLocalTransform() *
            constraint.parentFrame.GetTransform());
        joint.inChildBone = ToFrame(asset.bodies[asset.FindBody(constraint.childBone)].GetLocalTransform() *
            constraint.childFrame.GetTransform());
        return joint;
    }

    bool PhysicalArmFits(const Ragdoll& ragdoll, const FallArmSample& arm, const ImpactPalmGoal& goal, const PxTransform& contact)
    {
        const FallArmSetup& setup = arm.setup;
        if (goal.approach < 1.0f || !PalmFitsWound(arm.actualHand * setup.palmInHand, contact, .04f))
        {
            return false;
        }
        // 두 팔이 물리적으로 서로 다가간 경우에도 실제 관절 각도를 PA에 투영해 접촉을 확인한다.
        const std::array<PxTransform, 4> bones{arm.actualAnchor, ToFrame(ragdoll.GetBoneWorld(setup.shoulderBody)),
            ToFrame(ragdoll.GetBoneWorld(setup.elbowBody)), arm.actualHand};
        PxTransform projected = arm.actualAnchor;
        for (size_t link = 0; link < setup.armJoints.size(); ++link)
        {
            const FallArmJoint& joint = setup.armJoints[link];
            const PxQuat rotation = ((bones[link] * joint.inParentBone).q.getConjugate() *
                bones[link + 1].q * joint.inChildBone.q).getNormalized();
            const PxQuat limited = goal.limitJointRotation(joint.index, rotation);
            projected = projected * joint.inParentBone * PxTransform(limited) * joint.inChildBone.getInverse();
        }
        return PalmFitsWound(projected * setup.palmInHand, contact, .04f);
    }

    void WriteArmPose(const std::vector<PxTransform>& frames, const std::vector<int>& nodes, std::vector<Matrix4>& pose)
    {
        for (int node : nodes)
        {
            const Matrix4 stretch = Invert(PhysicsBoneFrame(pose[node])) * pose[node];
            pose[node] = ToMatrix(frames[node]) * stretch;
        }
    }
}

bool SkeletalMeshComponent::GetImpactPalmDistance(int& hitBody, float& meters) const
{
    hitBody = m_ImpactHandReach.body;
    const int hand = m_ImpactHandReach.hand;
    if (hitBody < 0 || static_cast<size_t>(hitBody) >= m_Ragdoll.GetBodyCount() || hand < 0)
    {
        return false;
    }
    const FallArmSetup& arm = m_FallArmSetups[hand];
    if (!arm.available || static_cast<size_t>(arm.handBody) >= m_Ragdoll.GetBodyCount())
    {
        return false;
    }
    const PxVec3 palm = ToFrame(m_Ragdoll.GetBoneWorld(arm.handBody)).transform(arm.palmInHand.p);
    const PxVec3 wound = ToFrame(m_Ragdoll.GetBoneWorld(hitBody)).transform(m_ImpactHandReach.pointInBone);
    meters = (palm - wound).magnitude();
    return true;
}

void SkeletalMeshComponent::SetImpactHandReachEnabled(bool enabled)
{
    if (m_ImpactHandReachEnabled && !enabled)
    {
        if (m_ImpactHandReach.hand >= 0 && IsActiveRagdoll() && IsOwnerDying())
        {
            HoldDyingPose(true);
        }
        ResetFallArms();
    }
    m_ImpactHandReachEnabled = enabled;
}

void SkeletalMeshComponent::ResetFallArms()
{
    m_Ragdoll.ReleaseWoundGrip();
    m_ImpactHandReach = {};
    m_Ragdoll.SetArmDriveScales({1.0f, 1.0f});
}

SkeletalMeshComponent::ImpactHandReach SkeletalMeshComponent::FindImpactHandReach(const std::vector<RagdollBodyImpulse>& impacts) const
{
    ImpactHandReach reach;
    if (!m_ImpactHandReachEnabled || !m_PhysicsAsset)
    {
        return reach;
    }
    const std::vector<RagdollBodyImpulse>::const_iterator firstHit = std::find_if(impacts.begin(), impacts.end(),
        [](const RagdollBodyImpulse& hit) -> bool
        {
            return hit.newProjectileHit && hit.fromProjectile;
        });
    if (firstHit == impacts.end())
    {
        return reach;
    }

    const int leftShoulder = FindBody(m_PhysicsSkeleton, m_Ragdoll, "LeftArm");
    const int rightShoulder = FindBody(m_PhysicsSkeleton, m_Ragdoll, "RightArm");
    int pelvis = FindBody(m_PhysicsSkeleton, m_Ragdoll, "Hips");
    if (pelvis < 0)
    {
        pelvis = FindBody(m_PhysicsSkeleton, m_Ragdoll, "Pelvis");
    }
    const std::array<int, 3> torsoBodies{leftShoulder, rightShoulder, pelvis};
    const WoundTorsoPose torso(m_Ragdoll, torsoBodies, ToFrame(GetComponentTransform()).q.getBasisVector2());

    const PhysicsWorld& physics = *GetOwner().GetWorld()->GetPhysicsWorld();
    const uint64_t step = physics.GetStepCount();
    const bool allowBriefReach = !IsFalling() && !IsGroundFallActive() && m_StandingUpState == StandingUpState::None;
    int activePriority = PhysicsBody::LowestWoundPriority + 1;
    ImpactPalmGoal currentGoal;
    if ((m_ImpactHandReach.woundJoint >= 0 || allowBriefReach) && SampleImpactHandTiming(physics, currentGoal))
    {
        const PxTransform activeBone = ToFrame(m_Ragdoll.GetBoneWorld(m_ImpactHandReach.body));
        if (torso.AllowsReach(activeBone.transform(m_ImpactHandReach.pointInBone), m_ImpactHandReach.waitingForFront))
        {
            activePriority = m_PhysicsAsset->bodies[m_ImpactHandReach.body].woundPriority;
        }
    }

    int selectedPriority = activePriority;
    float largestImpulse = 0;
    for (std::vector<RagdollBodyImpulse>::const_iterator entry = firstHit; entry != impacts.end(); ++entry)
    {
        const RagdollBodyImpulse& hit = *entry;
        if (!m_Ragdoll.IsPrimaryProjectileHit(hit, impacts))
        {
            continue;
        }
        const PhysicsBody& hitBody = m_PhysicsAsset->bodies[hit.body];
        PxTransform bodyPose;
        // 피격점이 몸통 바디 중심보다 뒤에 있으면 양손의 상처 짚기를 해제한다.
        if (m_Ragdoll.IsCharacterImpactBody(hit.body) && m_Ragdoll.GetBodyPose(hitBody.bone, bodyPose) &&
            (hit.position - bodyPose.p).dot(torso.plane.n) < 0.0f)
        {
            ImpactHandReach blocked;
            blocked.body = static_cast<int>(hit.body);
            blocked.blocksHandReach = true;
            return blocked;
        }
        if (!torso.AllowsReach(hit.position) || !hit.outwardNormal.isFinite() || hit.outwardNormal.magnitudeSquared() <= .5f)
        {
            continue;
        }
        const int priority = hitBody.woundPriority;
        const float impulse = hit.impulse.magnitudeSquared();
        if (priority > selectedPriority || (priority == selectedPriority && impulse <= largestImpulse))
        {
            continue;
        }
        const bool samePriority = priority == activePriority;
        if (samePriority && hit.body != static_cast<size_t>(m_ImpactHandReach.body))
        {
            continue;
        }
        const int woundJoint = m_Ragdoll.FindWoundJoint(hit.body);
        if (woundJoint < 0 && !allowBriefReach)
        {
            continue;
        }

        const PxTransform bone = ToFrame(m_Ragdoll.GetBoneWorld(hit.body));
        const PxVec3 pointInBone = bone.transformInv(hit.position);
        const PxVec3 normalInBone = bone.q.rotateInv(hit.outwardNormal.getNormalized());
        if (samePriority)
        {
            // 같은 등급은 먼저 짚은 상처를 유지한다. 같은 지점을 다시 맞으면 유지 시간만 갱신한다.
            if ((pointInBone - m_ImpactHandReach.pointInBone).magnitudeSquared() >= .04f * .04f ||
                normalInBone.dot(m_ImpactHandReach.normalInBone) <= .5f)
            {
                continue;
            }
            reach = m_ImpactHandReach;
            reach.gripAge = -1.0f;
        }
        else
        {
            reach = {};
            reach.body = static_cast<int>(hit.body);
            reach.woundJoint = woundJoint;
            reach.pointInBone = pointInBone;
            reach.normalInBone = normalInBone;
            reach.clock = physics.GetClockRevision();
            reach.approachStep = step;
            reach.torsoBodies = torsoBodies;
            if (torso.available)
            {
                reach.selection = SelectWoundHand(hit.position, hit.outwardNormal, torso.leftShoulder, torso.rightShoulder, torso.pelvis);
            }
        }
        reach.step = step;
        selectedPriority = priority;
        largestImpulse = impulse;
    }
    return reach;
}

bool SkeletalMeshComponent::SampleImpactHandTiming(const PhysicsWorld& physics, ImpactPalmGoal& goal) const
{
    const uint64_t step = physics.GetStepCount();
    if (m_ImpactHandReach.clock != physics.GetClockRevision() || step < m_ImpactHandReach.step ||
        static_cast<size_t>(m_ImpactHandReach.body) >= m_Ragdoll.GetBodyCount())
    {
        return false;
    }
    return goal.SampleTiming(ElapsedSeconds(m_ImpactHandReach.step, step), ElapsedSeconds(m_ImpactHandReach.approachStep, step),
        m_ImpactHandReach.woundJoint >= 0, m_ImpactHandReach.gripAge);
}

void SkeletalMeshComponent::ApplyImpactHandReach(const PhysicsWorld& physics, const std::array<FallArmSample, 2>& arms,
    std::vector<PxTransform>& frames, FallArmSnapshot& corrected)
{
    ImpactPalmGoal goal;
    if (!SampleImpactHandTiming(physics, goal))
    {
        ResetFallArms();
        return;
    }
    const uint64_t step = physics.GetStepCount();
    const int woundJoint = m_ImpactHandReach.woundJoint;
    const PxTransform bone = ToFrame(m_Ragdoll.GetBoneWorld(m_ImpactHandReach.body));
    goal.point = bone.transform(m_ImpactHandReach.pointInBone);
    const WoundTorsoPose torso(m_Ragdoll, m_ImpactHandReach.torsoBodies, ToFrame(GetComponentTransform()).q.getBasisVector2());
    if (!torso.AllowsReach(goal.point, m_ImpactHandReach.waitingForFront))
    {
        // 밀려난 상처는 기억하되 양손의 물리 고정과 직전 팔 자세는 즉시 해제한다.
        m_ImpactHandReach.waitingForFront = true;
        m_ImpactHandReach.hand = -1;
        m_ImpactHandReach.armHistory.hand = -1;
        m_ImpactHandReach.supportHistory.hand = -1;
        m_ImpactHandReach.supportStartStep = UINT64_MAX;
        goal.weight = 0.0f;
    }
    else if (m_ImpactHandReach.waitingForFront)
    {
        m_ImpactHandReach.waitingForFront = false;
        m_ImpactHandReach.approachStep = step;
        goal.weight = 0.0f;
    }
    if (goal.weight <= 0)
    {
        m_Ragdoll.ReleaseWoundGrip();
        m_Ragdoll.SetArmDriveScales({1.0f, 1.0f});
        return;
    }
    goal.torsoPlane = torso.available ? &torso.plane : nullptr;
    goal.normal = bone.q.rotate(m_ImpactHandReach.normalInBone);
    goal.hitNode = m_Ragdoll.GetBoneNodes()[m_ImpactHandReach.body];
    goal.selection = m_ImpactHandReach.selection;
    goal.hand = m_ImpactHandReach.hand;
    goal.briefReach = woundJoint < 0;
    if (woundJoint >= 0)
    {
        goal.history = &m_ImpactHandReach.armHistory;
        goal.supportHistory = &m_ImpactHandReach.supportHistory;
        goal.clavicleReachFraction = .27f;
        bool allowSupport = m_PhysicsAsset->bodies[m_ImpactHandReach.body].isCriticalWound;
        const FootSupportSnapshot& support = m_FootSupport.GetSnapshot();
        for (int side = 0; side < 2; ++side)
        {
            const FootLegSetup& leg = support.feet[side].leg;
            if (!leg.available || (goal.hitNode != leg.hipNode && goal.hitNode != leg.kneeNode))
            {
                continue;
            }
            goal.selection = {side, false};
            if (!IsFalling() && !IsGroundFallActive() && m_StandingUpState == StandingUpState::None)
            {
                const FootContactSample& injured = support.feet[side].contact;
                const FootContactSample& opposite = support.feet[1 - side].contact;
                const float totalImpulse = injured.normalImpulse + opposite.normalImpulse;
                const float load = totalImpulse > 1e-4f ? injured.normalImpulse / totalImpulse :
                    injured.grounded == opposite.grounded ? .5f : (injured.grounded ? 1.0f : 0.0f);
                m_ImpactHandReach.legLoad += .15f * (load - m_ImpactHandReach.legLoad);
                const bool freeLeg = injured.hasSample && !injured.grounded && opposite.grounded &&
                    !support.footstep.IsInProgress();
                m_ImpactHandReach.freeLegWeight = freeLeg ? PxMin(1.0f, m_ImpactHandReach.freeLegWeight + .08f) : 0;
                goal.freeLegWeight = m_ImpactHandReach.freeLegWeight;
                const PxVec3 thigh = frames[leg.kneeNode].p - frames[leg.hipNode].p;
                const PxVec3 offset = frames[goal.hitNode].transform(m_ImpactHandReach.pointInBone) - frames[leg.hipNode].p;
                const float thighDepth = PxClamp(offset.dot(thigh) / PxMax(1e-6f, thigh.magnitudeSquared()), 0.0f, 1.0f);
                // 허리를 손보다 천천히 굽혀 발 지지 제어가 체중 이동을 받아낼 시간을 준다.
                const float approachAge = ElapsedSeconds(m_ImpactHandReach.approachStep, step);
                const float phase = PxClamp((approachAge - ImpactPalmGoal::RecoilTime) / .80f, 0.0f, 1.0f);
                goal.legBendWeight = (.35f + .65f * thighDepth) * (.94f + .12f * m_ImpactHandReach.legLoad) *
                    (phase * phase * (3.0f - 2.0f * phase));
                goal.pelvisNode = m_PhysicsSkeleton.parents[leg.hipNode];
                goal.injuredLeg = &leg;
                goal.oppositeLeg = &support.feet[1 - side].leg;
                const FootstepIKSnapshot& ik = m_FootstepIK.GetSnapshot();
                if (ik.status == FootstepIKStatus::Applied && ik.revision == support.contactRevision)
                {
                    for (size_t index = 0; index < goal.steppingLegAnchors.size(); ++index)
                    {
                        const int foot = index == 0 ? side : 1 - side;
                        if (ik.motionTargets[foot] && support.footstep.feet[foot].IsInProgress())
                        {
                            goal.steppingLegAnchors[index] = ik.anchorNodes[foot];
                        }
                    }
                }
            }
            else if (IsGroundFallActive() && m_StandingUpState == StandingUpState::None && arms[side].setup.chestBody >= 0)
            {
                PhysicsGroundContact ground;
                const int root = m_Ragdoll.GetImpactRootBody();
                const bool onTorso = m_Ragdoll.GetBodyGroundContact(arms[side].setup.chestBody, ground) ||
                    (root >= 0 && m_Ragdoll.GetBodyGroundContact(root, ground));
                const PxVec3 up = arms[side].actualChest.q.rotate(arms[side].setup.upInChest);
                const bool resting = onTorso && PxAbs(up.dot(ground.normal)) < .65f && support.hasCenterOfMassVelocity &&
                    support.centerOfMassVelocity.magnitudeSquared() < .6f * .6f;
                m_ImpactHandReach.restingLegWeight = PxClamp(m_ImpactHandReach.restingLegWeight + (resting ? .04f : -.05f), 0.0f, 1.0f);
                goal.restingLegWeight = m_ImpactHandReach.restingLegWeight;
                goal.injuredLeg = &leg;
                goal.pelvisNode = m_PhysicsSkeleton.parents[leg.hipNode];
                goal.legBendWeight = 0;
            }
            // 다리를 짚을 때는 발을 옮기거나 넘어지는 동안 다른 팔을 균형 잡는 데 쓴다.
            allowSupport = allowSupport && goal.injuredLeg && !support.footstep.IsInProgress() &&
                (!IsGroundFallActive() || goal.restingLegWeight >= .5f);
            break;
        }
        uint64_t& supportStart = m_ImpactHandReach.supportStartStep;
        if (allowSupport && m_Ragdoll.IsHoldingWound())
        {
            supportStart = (std::min)(supportStart, step);
        }
        else if (!allowSupport || goal.weight >= 1.0f)
        {
            supportStart = UINT64_MAX;
        }
        if (supportStart != UINT64_MAX)
        {
            const float held = static_cast<float>((step - supportStart) * PhysicsWorld::FixedDeltaTime);
            goal.supportApproach = PxClamp((held - .10f) / ImpactPalmGoal::ReachTime, 0.0f, 1.0f);
        }
    }
    const FallArmSetup& leftArm = arms[0].setup;
    goal.limitJointRotation = [this, &leftArm](int index, const PxQuat& raw) -> PxQuat
    {
        const PhysicsConstraint& joint = m_PhysicsAsset->constraints[index];
        const float swingYSign = index == leftArm.armJoints[0].index ? leftArm.forwardSwingYSign : 0.0f;
        const Quaternion rotation(DirectX::XMVectorSet(raw.x, raw.y, raw.z, raw.w));
        const Quaternion limited = m_Ragdoll.UsesArticulation() ?
            ClampArticulationDriveTarget(joint, rotation, nullptr, swingYSign) : ClampD6DriveTarget(joint, rotation, nullptr, swingYSign);
        DirectX::XMFLOAT4 value;
        DirectX::XMStoreFloat4(&value, limited);
        return PxQuat(value.x, value.y, value.z, value.w);
    };
    if (!ApplyImpactPalmTarget(goal, arms, m_PhysicsSkeleton.parents, frames, corrected))
    {
        if (woundJoint >= 0)
        {
            m_ImpactHandReach.armHistory.hand = -1;
            m_ImpactHandReach.supportHistory.hand = -1;
            m_Ragdoll.ReleaseWoundGrip();
            m_Ragdoll.SetArmDriveScales({1.0f, 1.0f});
        }
        else
        {
            ResetFallArms();
        }
        return;
    }
    m_ImpactHandReach.hand = goal.hand;
    if (woundJoint >= 0)
    {
        const FallArmSample& arm = arms[goal.hand];
        const PxTransform palm = arm.actualHand * arm.setup.palmInHand;
        const FallArmTarget& target = corrected.arms[goal.hand];
        const bool canHold = target.canDriveWoundGrip || PhysicalArmFits(m_Ragdoll, arm, goal, target.palm);
        const PxTransform& driveTarget = m_Ragdoll.IsHoldingWound() || canHold ? target.palm : target.assistPalm;
        m_Ragdoll.DriveWoundGrip(woundJoint, arm.setup.handBody, m_ImpactHandReach.body, palm,
            driveTarget, goal.weight, canHold, target.canAssistWoundReach);
        const bool holding = m_Ragdoll.IsHoldingWound();
        if (holding && m_ImpactHandReach.gripAge < 0)
        {
            // 같은 관절의 다른 상처가 갱신돼도 선택한 상처의 손 유지 시간은 보존한다.
            m_ImpactHandReach.gripAge = ElapsedSeconds(m_ImpactHandReach.step, step);
        }
        const FallArmTarget& support = corrected.arms[1 - goal.hand];
        if (support.applied && holding)
        {
            const FallArmSample& other = arms[1 - goal.hand];
            m_Ragdoll.DriveWoundSupport(arm.setup.handBody, other.setup.handBody,
                other.actualHand * other.setup.palmInHand, support.palm, support.weight);
        }
        else
        {
            m_Ragdoll.ReleaseWoundSupport();
        }
    }
    // 보조손이 참여하면 그 팔의 추종 강도만 주손보다 완만하게 올린다.
    const float base = m_Ragdoll.GetArmDriveStrength();
    const float tracking = PxMax(base, .8f);
    std::array<float, 2> scales{base / tracking, base / tracking};
    scales[goal.hand] += (1.0f - scales[goal.hand]) * goal.weight;
    const int otherSide = 1 - goal.hand;
    scales[otherSide] += (1.0f - scales[otherSide]) * .55f * corrected.arms[otherSide].weight;
    m_Ragdoll.SetArmDriveScales(scales, tracking);
}

void SkeletalMeshComponent::InitializeFallArms()
{
    m_FallArmsInitialized = true;
    m_FallArmSetups = {};
    if (!m_SkeletalMesh || !m_PhysicsAsset || m_PhysicsSkeleton.names.empty())
    {
        return;
    }
    const std::vector<GraphNode> reference(m_SkeletalMesh->m_SceneGraph.get(),
        m_SkeletalMesh->m_SceneGraph.get() + m_SkeletalMesh->m_NumNodes);
    std::vector<Matrix4> referenceWorld;
    std::string error;
    if (!EvaluatePhysicsPose(m_PhysicsSkeleton, reference, Matrix4(kIdentity), referenceWorld, error))
    {
        return;
    }
    const int leftArm = FindNode(m_PhysicsSkeleton, "LeftArm");
    const int rightArm = FindNode(m_PhysicsSkeleton, "RightArm");
    if (leftArm < 0 || rightArm < 0)
    {
        return;
    }
    PxVec3 right = ToFrame(referenceWorld[rightArm]).p - ToFrame(referenceWorld[leftArm]).p;
    right.y = 0;
    if (right.normalize() < 1e-6f)
    {
        return;
    }
    const PxVec3 up(0, 1, 0);
    // PA와 같은 정면 기준을 쓴다. 왼쪽과 위쪽의 외적은 위쪽과 오른쪽의 외적과 같다.
    const PxVec3 forward = up.cross(right);
    const std::vector<int>& bodies = m_Ragdoll.GetBoneNodes();
    for (size_t side = 0; side < m_FallArmSetups.size(); ++side)
    {
        FallArmSetup& setup = m_FallArmSetups[side];
        const std::string prefix = side == 0 ? "Left" : "Right";
        setup.clavicleNode = FindNode(m_PhysicsSkeleton, prefix + "Shoulder");
        setup.shoulderNode = FindNode(m_PhysicsSkeleton, prefix + "Arm");
        setup.elbowNode = FindNode(m_PhysicsSkeleton, prefix + "ForeArm");
        setup.handNode = FindNode(m_PhysicsSkeleton, prefix + "Hand");
        const int middle = FindNode(m_PhysicsSkeleton, prefix + "HandMiddle1");
        const int index = FindNode(m_PhysicsSkeleton, prefix + "HandIndex1");
        const int pinky = FindNode(m_PhysicsSkeleton, prefix + "HandPinky1");
        if (setup.shoulderNode < 0 || setup.elbowNode < 0 || setup.handNode < 0 || middle < 0 || index < 0 || pinky < 0)
        {
            continue;
        }
        for (int parent = m_PhysicsSkeleton.parents[setup.shoulderNode]; parent >= 0; parent = m_PhysicsSkeleton.parents[parent])
        {
            const std::vector<int>::const_iterator body = std::find(bodies.begin(), bodies.end(), parent);
            if (body != bodies.end())
            {
                setup.anchorNode = parent;
                setup.anchorBody = static_cast<int>(body - bodies.begin());
                break;
            }
        }
        const std::vector<int>::const_iterator hand = std::find(bodies.begin(), bodies.end(), setup.handNode);
        const std::vector<int>::const_iterator shoulderBody = std::find(bodies.begin(), bodies.end(), setup.shoulderNode);
        const std::vector<int>::const_iterator elbowBody = std::find(bodies.begin(), bodies.end(), setup.elbowNode);
        if (setup.anchorNode < 0 || hand == bodies.end() || shoulderBody == bodies.end() || elbowBody == bodies.end())
        {
            continue;
        }
        setup.handBody = static_cast<int>(hand - bodies.begin());
        setup.shoulderBody = static_cast<int>(shoulderBody - bodies.begin());
        setup.elbowBody = static_cast<int>(elbowBody - bodies.begin());
        const int chain[] = {setup.anchorNode, setup.shoulderNode, setup.elbowNode, setup.handNode};
        bool linked = true;
        for (size_t link = 0; link < setup.armJoints.size(); ++link)
        {
            const std::string& parent = m_PhysicsSkeleton.names[chain[link]];
            const int constraint = m_PhysicsAsset->FindConstraint(parent, m_PhysicsSkeleton.names[chain[link + 1]]);
            if (constraint < 0 || m_PhysicsAsset->constraints[constraint].parentBone != parent)
            {
                linked = false;
                break;
            }
            setup.armJoints[link] = MakeArmJoint(*m_PhysicsAsset, constraint);
        }
        if (!linked)
        {
            continue;
        }
        if (setup.anchorNode == setup.clavicleNode)
        {
            const std::vector<PhysicsConstraint>& joints = m_PhysicsAsset->constraints;
            const std::vector<PhysicsConstraint>::const_iterator joint = std::find_if(joints.begin(), joints.end(),
                [&](const PhysicsConstraint& entry) -> bool
                {
                    return entry.childBone == m_PhysicsSkeleton.names[setup.clavicleNode];
                });
            if (joint != joints.end())
            {
                setup.chestBody = m_PhysicsAsset->FindBody(joint->parentBone);
                if (setup.chestBody >= 0)
                {
                    setup.chestNode = bodies[setup.chestBody];
                    setup.clavicleJoint = MakeArmJoint(*m_PhysicsAsset, static_cast<int>(joint - joints.begin()));
                    setup.upInChest = ToFrame(referenceWorld[setup.chestNode]).q.rotateInv(up);
                }
            }
        }
        const PxTransform anchor = ToFrame(referenceWorld[setup.anchorNode]);
        const PxTransform shoulder = ToFrame(referenceWorld[setup.shoulderNode]);
        const PxTransform elbow = ToFrame(referenceWorld[setup.elbowNode]);
        const PxTransform wrist = ToFrame(referenceWorld[setup.handNode]);
        setup.upperLength = (elbow.p - shoulder.p).magnitude();
        setup.lowerLength = (wrist.p - elbow.p).magnitude();
        setup.forwardInAnchor = anchor.q.rotateInv(forward);
        setup.rightInAnchor = anchor.q.rotateInv(right);
        if (side == 0)
        {
            // 양의 Y 회전이 팔꿈치를 움직이는 방향을 기준 자세에서 캐릭터 정면과 비교한다.
            const PxVec3 swingAxis = (anchor.q * setup.armJoints[0].inParentBone.q).getBasisVector1();
            const PxVec3 upperArm = (elbow.p - shoulder.p).getNormalized();
            const float forwardSweep = swingAxis.cross(upperArm).dot(forward);
            if (PxAbs(forwardSweep) > 1e-4f)
            {
                setup.forwardSwingYSign = forwardSweep > 0.0f ? 1.0f : -1.0f;
            }
        }
        PxVec3 fingers = ToFrame(referenceWorld[middle]).p - wrist.p;
        PxVec3 radial = ToFrame(referenceWorld[index]).p - ToFrame(referenceWorld[pinky]).p;
        if (fingers.normalize() < 1e-6f || radial.normalize() < 1e-6f)
        {
            continue;
        }
        // 손바닥 프레임의 +Y는 손등, -Y는 손바닥이다.
        // PA 손 관절의 +Z가 손등을 향하는 것과 동일하게 좌우 부호를 맞춘다.
        PxVec3 palmUp = radial.cross(fingers) * (side == 0 ? 1.0f : -1.0f);
        if (palmUp.normalize() < 1e-6f)
        {
            continue;
        }
        const PhysicsBody& shape = m_PhysicsAsset->bodies[setup.handBody];
        setup.handShape.inBone = ToFrame(shape.GetLocalTransform());
        if (shape.shape == PhysicsShapeType::Box)
        {
            setup.handShape.halfExtents = PxVec3(shape.halfExtents.x, shape.halfExtents.y, shape.halfExtents.z);
        }
        else
        {
            setup.handShape.radius = shape.radius;
            setup.handShape.halfExtents.x = shape.shape == PhysicsShapeType::Capsule ? shape.halfLength : 0;
        }
        const PxTransform body = wrist * setup.handShape.inBone;
        const PxVec3 center = body.p - palmUp * setup.handShape.GetHalfExtent(body.q.rotateInv(palmUp));
        const PxVec3 palmRight = palmUp.cross(fingers).getNormalized();
        const PxTransform palm(center, PxQuat(PxMat33(palmRight, palmUp, fingers)).getNormalized());
        setup.palmInHand = wrist.getInverse() * palm;
        setup.available = setup.upperLength > 1e-5f && setup.lowerLength > 1e-5f && setup.palmInHand.isSane();
    }
}

void SkeletalMeshComponent::ApplyArmTargets(std::vector<Matrix4>& target)
{
    if (m_ImpactHandReach.body < 0)
    {
        return;
    }
    World* world = GetOwner().GetWorld();
    PhysicsWorld* physics = world ? world->GetPhysicsWorld() : nullptr;
    if (!physics || (m_ImpactHandReach.woundJoint < 0 && (IsGroundFallActive() || IsFalling() || m_StandingUpState != StandingUpState::None)))
    {
        ResetFallArms();
        return;
    }
    if (!m_FallArmsInitialized)
    {
        InitializeFallArms();
    }
    std::vector<PxTransform> frames;
    frames.reserve(target.size());
    for (const Matrix4& matrix : target)
    {
        frames.push_back(ToFrame(matrix));
    }
    std::array<FallArmSample, 2> arms;
    for (size_t side = 0; side < arms.size(); ++side)
    {
        FallArmSample& arm = arms[side];
        arm.setup = m_FallArmSetups[side];
        if (arm.setup.available)
        {
            arm.actualAnchor = ToFrame(m_Ragdoll.GetBoneWorld(arm.setup.anchorBody));
            arm.actualHand = ToFrame(m_Ragdoll.GetBoneWorld(arm.setup.handBody));
            if (m_ImpactHandReach.woundJoint >= 0 && arm.setup.chestBody >= 0)
            {
                arm.actualChest = ToFrame(m_Ragdoll.GetBoneWorld(arm.setup.chestBody));
            }
        }
    }
    FallArmSnapshot corrected;
    ApplyImpactHandReach(*physics, arms, frames, corrected);
    WriteArmPose(frames, corrected.correctedNodes, target);
}
